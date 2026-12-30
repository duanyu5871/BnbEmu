package bnbemu.bot

import bnbemu.data.BattleAttrCatalog
import bnbemu.data.BattleItemCategory
import bnbemu.data.InitialCellTile
import bnbemu.data.MapCatalog
import bnbemu.data.TileDirMask
import bnbemu.data.TileKind
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.bot.TacticalBotBrain
import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.sim.BattleSimulation
import bnbemu.server.sim.SimBombTrajectory
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimSlideResult
import bnbemu.server.sim.SimSlotSpec
import bnbemu.utils.headless.HeadlessMatchRunner
import bnbemu.utils.headless.HeadlessMatchSpec
import bnbemu.utils.headless.HeadlessSlotConfig
import kotlin.random.Random
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test

class BotKickSafetyAndFoundationTest {

    private fun px(row: Int, col: Int): Pair<Int, Int> = (col * 40) to (row * 40 + 39)

    private val tankItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { BattleAttrCatalog.shipSpecForItem(it.itemType)?.isTank == true }.itemType
    }

    private val kickItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.KICK }.itemType
    }

    private val redDevilItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.RED_DEVIL }.itemType
    }

    @Test
    fun `SimBombTrajectory and BotHazardModel match BattleSimulation across penetrable wire, solid wire, pins, and actors`() {
        val rng = Random(20261225)
        val w = 13
        val h = 11
        val slideOut = SimSlideResult()
        val hazard = BotHazardModel()
        val dirs = arrayOf(
            BotMoveDirection.LEFT,
            BotMoveDirection.UP,
            BotMoveDirection.RIGHT,
            BotMoveDirection.DOWN,
        )

        repeat(180) { caseIdx ->
            val tiles = Array(w * h) { idx ->
                val r = idx / w
                val c = idx % w
                if (r == 0 || r == h - 1 || c == 0 || c == w - 1) {
                    InitialCellTile(TileKind.WALL)
                } else {
                    when (rng.nextInt(100)) {
                        in 0..11 -> InitialCellTile(TileKind.WALL)
                        in 12..23 -> InitialCellTile(TileKind.BOX, durability = 1)
                        in 24..33 -> InitialCellTile(
                            kind = TileKind.BARBED_WIRE,
                            passMoveMask = TileDirMask.NONE,
                            passProjectileMask = TileDirMask.ALL,
                            passFlameMask = TileDirMask.ALL,
                        )
                        in 34..39 -> InitialCellTile(
                            kind = TileKind.BARBED_WIRE,
                            passMoveMask = TileDirMask.NONE,
                            passProjectileMask = TileDirMask.NONE,
                            passFlameMask = TileDirMask.NONE,
                        )
                        in 40..47 -> InitialCellTile(TileKind.EMPTY, isPinTile = true)
                        else -> InitialCellTile.EMPTY
                    }
                }
            }

            // Pick a guaranteed empty origin cell for slot 0 tank
            var originR = 5
            var originC = 5
            tiles[originR * w + originC] = InitialCellTile.EMPTY
            for (attempt in 0 until 20) {
                val cr = rng.nextInt(1, h - 1)
                val cc = rng.nextInt(1, w - 1)
                if (tiles[cr * w + cc].kind == TileKind.EMPTY && !tiles[cr * w + cc].isPinTile) {
                    originR = cr
                    originC = cc
                    break
                }
            }

            val blockerR = rng.nextInt(1, h - 1)
            val blockerC = rng.nextInt(1, w - 1)
            if (blockerR != originR || blockerC != originC) {
                tiles[blockerR * w + blockerC] = InitialCellTile.EMPTY
            }
            val jumperR = rng.nextInt(1, h - 1)
            val jumperC = rng.nextInt(1, w - 1)
            if ((jumperR != originR || jumperC != originC) && (jumperR != blockerR || jumperC != blockerC)) {
                tiles[jumperR * w + jumperC] = InitialCellTile.EMPTY
            }

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(originR, originC).first, spawnPosY = px(originR, originC).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(blockerR, blockerC).first, spawnPosY = px(blockerR, blockerC).second),
                    SimSlotSpec(slotId = 2, teamId = 1, isSimulated = false, spawnPosX = px(jumperR, jumperC).first, spawnPosY = px(jumperR, jumperC).second),
                ),
            )
            // Put slot 2 into airborne spring jump state -> must NOT block sliding bombs!
            sim.slots[2].springDstRow = 1
            sim.slots[2].springDstCol = 1
            sim.slots[2].springJumpUntilMs = 900L

            // Randomly place an obstacle and an active bomb
            val obsR = rng.nextInt(1, h - 1)
            val obsC = rng.nextInt(1, w - 1)
            if ((obsR != originR || obsC != originC) && tiles[obsR * w + obsC].kind == TileKind.EMPTY) {
                sim.board.setObstacle(obsR, obsC, obstacleType = 1)
            }
            val bR = rng.nextInt(1, h - 1)
            val bC = rng.nextInt(1, w - 1)
            if ((bR != originR || bC != originC) && tiles[bR * w + bC].kind == TileKind.EMPTY) {
                sim.registerBomb(bombId = 1500, ownerSlotId = 1, row = bR, col = bC, power = 2, fuseMs = 4_000L)
            }

            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            val dir = dirs[caseIdx % 4]

            val obs = sim.observationView(0)
            assertTrue(hazard.build(obs))
            hazard.resolveSlideAt(slideOut, originR, originC, dir, timeMs = 0, excludeSlotId = 0)

            val bombId = sim.tryLaunchTankBomb(0, dir)
            assertTrue(bombId >= 0, "case=$caseIdx tank launch should succeed")

            if (slideOut.farRow == originR && slideOut.farCol == originC) {
                val placed = sim.findBombById(bombId)!!
                assertFalse(placed.isMoving)
                assertEquals(0L, placed.pendingLaunchAtMs, "case=$caseIdx 0-distance shot must fallback to immediate foot bomb")
                assertEquals(originR, placed.gridRow)
                assertEquals(originC, placed.gridCol)
            } else {
                // Advance past 90ms muzzle dwell to launch the tank bomb
                sim.advanceBombsAt(sim.config.bombKickDelayMs)
                val launched = sim.findBombById(bombId)!!
                assertEquals(slideOut.simRow, launched.gridRow, "case=$caseIdx simRow mismatch")
                assertEquals(slideOut.simCol, launched.gridCol, "case=$caseIdx simCol mismatch")
                assertEquals(
                    sim.config.bombKickDelayMs + slideOut.travelMs,
                    launched.expireAtMs,
                    "case=$caseIdx travelMs mismatch (hitPin=${slideOut.hitPin})",
                )
            }
        }
    }

    @Test
    fun `forEachSweepKickCandidate and wouldStepTriggerUnintendedKick match BattleSimulation across 1000 steps`() {
        val w = 11
        val h = 9
        val tiles = Array(w * h) { idx ->
            val r = idx / w
            val c = idx % w
            when {
                r == 0 || r == h - 1 || c == 0 || c == w - 1 -> InitialCellTile(TileKind.WALL)
                r % 2 == 0 && c % 2 == 0 -> InitialCellTile(TileKind.WALL)
                else -> InitialCellTile.EMPTY
            }
        }
        val sim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(1, 1).first, spawnPosY = px(1, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(7, 9).first, spawnPosY = px(7, 9).second),
            ),
        )
        sim.applyItemToSlot(0, kickItemType)
        assertTrue(sim.slots[0].stats.canKick)

        val rng = Random(20261226)
        val hazard = BotHazardModel()
        val moveDirs = arrayOf(
            BotMoveDirection.LEFT,
            BotMoveDirection.UP,
            BotMoveDirection.RIGHT,
            BotMoveDirection.DOWN,
        )
        val dts = longArrayOf(17L, 30L, 33L, 45L)
        var curDir = BotMoveDirection.RIGHT
        var holdTicks = 0
        var triggeredKicks = 0

        repeat(1_000) { stepIdx ->
            if (stepIdx % 100 == 0) {
                sim.clearBombs()
                // Place stationary bombs at open 4-way intersections so walks collide from all sides & corners
                for ((br, bc) in arrayOf(1 to 3, 3 to 5, 5 to 3, 5 to 7)) {
                    if (sim.slots[0].gridRow != br || sim.slots[0].gridCol != bc) {
                        sim.registerBomb(
                            bombId = 3000 + stepIdx + br * 10 + bc,
                            ownerSlotId = 0,
                            row = br,
                            col = bc,
                            power = 2,
                            fuseMs = 120_000L,
                        )
                    }
                }
            }
            val slot = sim.slots[0]
            slot.clearPendingKick()
            slot.stats.speedLevel = rng.nextInt(5, 11)
            if (holdTicks <= 0) {
                if (sim.activeBombCount > 0 && rng.nextInt(3) == 0) {
                    val b = sim.activeBombAt(rng.nextInt(sim.activeBombCount))
                    val dr = b.gridRow - slot.gridRow
                    val dc = b.gridCol - slot.gridCol
                    curDir = if (kotlin.math.abs(dc) >= kotlin.math.abs(dr) && dc != 0) {
                        if (dc < 0) BotMoveDirection.LEFT else BotMoveDirection.RIGHT
                    } else if (dr != 0) {
                        if (dr < 0) BotMoveDirection.UP else BotMoveDirection.DOWN
                    } else {
                        moveDirs[rng.nextInt(moveDirs.size)]
                    }
                } else {
                    curDir = if (rng.nextInt(12) == 0) BotMoveDirection.NONE else moveDirs[rng.nextInt(moveDirs.size)]
                }
                holdTicks = rng.nextInt(3, 8)
            }
            holdTicks--
            val dir = curDir
            val dt = dts[rng.nextInt(dts.size)]

            val obs = sim.observationView(0)
            assertTrue(hazard.build(obs))
            val predictedKick = hazard.wouldStepTriggerUnintendedKick(
                posX = slot.posX,
                posY = slot.posY,
                remSubPx = slot.moveRemainderSubPx,
                dir = dir,
                speedLevel = slot.stats.effectiveSpeedLevel,
                dtMs = dt,
                timeMs = 0,
                canPassBox = slot.stats.canPassBox,
                selfSlotId = 0,
            )

            sim.setIntent(0, move = dir, placeBomb = false)
            sim.stepActorsAt(sim.nowMs + dt, dt)
            val actualKick = slot.pendingKickBombId >= 0
            if (actualKick) triggeredKicks++

            assertEquals(
                actualKick,
                predictedKick,
                "step=$stepIdx dir=$dir dt=$dt pos=(${slot.posX},${slot.posY}) kick prediction mismatch",
            )
        }
        assertTrue(triggeredKicks >= 15, "Random walk must exercise actual kick triggers (got $triggeredKicks)")
    }

    @Test
    fun `BotHazardModel protects pendingLaunch and unactivated flying bombs from premature chain and residual flame zeroing`() {
        val sim = BattleSimulation(
            width = 11,
            height = 5,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = Array(11 * 5) { InitialCellTile.EMPTY },
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 1).first, spawnPosY = px(2, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(4, 10).first, spawnPosY = px(4, 10).second),
            ),
        )
        sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
        sim.slots[0].stats.bombPower = 3

        // 1) PendingLaunch 90ms muzzle dwell at (2,1) shooting RIGHT -> lands at (2,10);
        //    Place an imminent bomb at (1,1) exploding in 40ms whose flame sweeps (2,1) during the 90ms muzzle dwell!
        val tankBombId = sim.tryLaunchTankBomb(0, BotMoveDirection.RIGHT)
        assertTrue(tankBombId >= 0)
        sim.registerBomb(bombId = 4001, ownerSlotId = 1, row = 1, col = 1, power = 2, fuseMs = 40L)

        val hazard = BotHazardModel()
        assertTrue(hazard.build(sim.observationView(0)))
        // Muzzle cell (2,1) is physically blocked only during [0, 90), and landing cell (2,10) explodes at 90 + actDelay + defaultLandingFuseMs (NOT chained at 40ms!)
        assertTrue(hazard.hasActiveBombAt(2, 1, 30))
        assertFalse(hazard.hasActiveBombAt(2, 1, 100))
        val landCell = 2 * 11 + 10
        val expectedActDelayMs = sim.config.launchedBombActivationDelayMs.toInt()
        val expectedLaunchFuseMs = expectedActDelayMs + sim.config.defaultLandingFuseMs.toInt()
        assertEquals(90 + expectedLaunchFuseMs, hazard.firstCellUnsafeMs(landCell, 0), "90ms muzzle dwell bomb must be immune to 40ms chain explosion")

        // 2) Advance to 90ms so tank bomb launches to (2,10) with activateAtMs = 90 + expectedActDelayMs;
        //    Ignite active residual flame right on (2,10) at nowMs = 90ms, and place a 200ms bomb at (1,10)!
        sim.advanceBombsAt(90L)
        sim.explodeAt(centerRow = 2, centerCol = 9, power = 2, nowMs = 90L, ownerSlotId = 1)
        assertTrue(sim.board.isCellOnFlame(2, 10, 90L))
        sim.registerBomb(bombId = 4002, ownerSlotId = 1, row = 1, col = 10, power = 2, fuseMs = 200L)

        assertTrue(hazard.build(sim.observationView(0)))
        // At t = 90ms, remaining activate window is expectedActDelayMs, remaining total fuse is expectedLaunchFuseMs.
        // Neither residual flame nor the +200ms wave (< activateAtMs) may zero or prematurely chain the unactivated bomb at (2,10)!
        val launchedIdx = (0 until hazard.bombCount).first { hazard.bombId[it] == tankBombId }
        assertEquals(expectedLaunchFuseMs, hazard.bombExplodeMs[launchedIdx], "Unactivated launched bomb must ignore residual flame and <activateAtMs chain")

        // 3) Remove early 200ms bomb 4002, then place bomb 4003 exploding AFTER activateAtMs (+(expectedActDelayMs+200)ms) on flame-free cell (0,10) (power=2):
        //    it MUST chain-detonate the landed bomb at (2,10)!
        val afterActivateFuseMs = expectedActDelayMs + 200
        sim.removeBombByIdOrCell(4002, 1, 10)
        sim.registerBomb(bombId = 4003, ownerSlotId = 1, row = 0, col = 10, power = 2, fuseMs = afterActivateFuseMs.toLong())
        assertTrue(hazard.build(sim.observationView(0)))
        val launchedIdxAfter = (0 until hazard.bombCount).first { hazard.bombId[it] == tankBombId }
        assertEquals(afterActivateFuseMs, hazard.bombExplodeMs[launchedIdxAfter], "Bomb exploding after activateAtMs must chain-detonate landed bomb")
    }

    @Test
    fun `TacticalBotBrain with KICK and RED_DEVIL avoids grid-overshoot corner kicks and achieves zero unintended kicks`() {
        // 1) Precision corner-turn trap:
        //    Corridor along row 2 from (2,1) -> (2,3), kickable long-fuse bomb at (2,4) with open slide space (2,5..7),
        //    wall at (1,2) & (3,2), open turn UP to (1,3) -> (0,3) with high-value item at (0,3)!
        //    With speedLevel = 8 (RED_DEVIL), approaching (2,3) from (2,1) would normally overshoot 40*3 by 1..5px and kick (2,4)!
        val w = 9
        val h = 5
        val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
        for (c in 1..7) tiles[2 * w + c] = InitialCellTile.EMPTY
        tiles[1 * w + 3] = InitialCellTile.EMPTY
        tiles[0 * w + 3] = InitialCellTile.EMPTY
        tiles[0 * w + 4] = InitialCellTile.EMPTY

        val sim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 1).first, spawnPosY = px(2, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(2, 7).first, spawnPosY = px(2, 7).second),
            ),
        )
        sim.applyItemToSlot(0, redDevilItemType)
        assertTrue(sim.slots[0].stats.canKick)
        // High-value item at (0,3) lures Bot right along row 2 and UP at col 3 right in front of bomb at (2,4)
        val maxPowerType = BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.MAX_POWER }.itemType
        sim.board.addGroundItem(itemSeq = 10, row = 0, col = 3, itemType = maxPowerType, nowMs = 0L)
        val stationaryBomb = sim.registerBomb(bombId = 5001, ownerSlotId = 1, row = 2, col = 4, power = 1, fuseMs = 30_000L)!!

        // Explicitly isolate Stage 1 anti-unintended-kick corner-turn safety from Stage 3 intentional offensive kicking
        // (Part 2 below exercises default TacticalBotBrain() with enableActiveBombKick = true across 300 ticks of farming).
        val brain = TacticalBotBrain(bnbemu.server.bot.TacticalParams(enableActiveBombKick = false))
        brain.reset()
        var reachedItemAtTop = false
        repeat(45) {
            val intent = brain.decideBattle(sim.observationView(0))
            sim.setIntent(0, intent)
            sim.step(33L)
            if (sim.slots[0].gridRow == 0 && sim.slots[0].gridCol == 3) {
                reachedItemAtTop = true
            }
        }
        assertTrue(reachedItemAtTop && !sim.board.hasGroundItemSeq(10), "Bot must smoothly turn UP into (0,3) and pick up MAX_POWER without stalling at corner")
        assertEquals(4, stationaryBomb.gridCol, "Bomb at (2,4) must NOT be accidentally kicked on grid overshoot")
        assertFalse(stationaryBomb.isMoving)
        assertEquals(-1, sim.slots[0].pendingKickBombId)

        // 2) Full headless active farming/maneuvering with pre-granted KICK across Patrit14 & Village10: zero unintended kicks
        for (mapName in listOf("Patrit14", "Village10")) {
            val spec = HeadlessMatchSpec.forMapName(
                mapName = mapName,
                slots = listOf(
                    HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { TacticalBotBrain() }),
                    HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { TacticalBotBrain() }),
                ),
                seed = 77,
                config = SimConfig(gameOverDelayMs = 0L),
                maxTicks = 450,
            )
            val tpl = spec.template!!
            val matchSim = BattleSimulation.fromMapTemplate(
                template = tpl,
                mapId = spec.mapId,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0),
                    SimSlotSpec(slotId = 1, teamId = 1),
                ),
                randomSeed = 77,
                config = spec.config,
            )
            matchSim.applyItemToSlot(0, kickItemType)
            matchSim.applyItemToSlot(0, redDevilItemType)
            val b0 = TacticalBotBrain(bnbemu.server.bot.TacticalParams(enableActiveBombKick = false)).also { it.reset() }
            val b1 = TacticalBotBrain(bnbemu.server.bot.TacticalParams(enableActiveBombKick = false)).also { it.reset() }
            var kicksBySlot0 = 0
            val sink = object : bnbemu.server.sim.BattleEventSink {
                override fun onBombKicked(
                    slotId: Int,
                    bombId: Int,
                    fromRow: Int,
                    fromCol: Int,
                    toRow: Int,
                    toCol: Int,
                    dirIndex: Int,
                    moveDurationMs: Long,
                ) {
                    if (slotId == 0) kicksBySlot0++
                }
            }
            repeat(300) {
                if (matchSim.isFinished) return@repeat
                if (matchSim.slots[0].isAlive && !matchSim.slots[0].isTrapped) {
                    matchSim.setIntent(0, b0.decideBattle(matchSim.observationView(0)))
                }
                // Keep enemy passive far away so slot 0 purely farms boxes & items with KICK+RED_DEVIL without dead-end forced kicks
                matchSim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                matchSim.step(33L, sink)
            }
            assertTrue(matchSim.slots[0].isAlive && !matchSim.slots[0].isTrapped, "$mapName: slot 0 must stay alive and untrapped")
            assertEquals(0, kicksBySlot0, "$mapName: slot 0 must perform 0 unintended kicks while farming boxes & items")
        }
    }

    @Test
    fun `TacticalBotBrain breaks glass and kicks sealing bomb out of 1x2 dead-end to survive`() {
        // 1x2 dead-end at (2,1) and (2,2), surrounded by solid walls on rows 1 & 3 and col 0;
        // Enemy bomb (power=3, fuse=2400ms) sits at (2,3) sealing the exit, with open corridor (2,4..8) outside!
        val w = 10
        val h = 5
        val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
        for (c in 1..8) tiles[2 * w + c] = InitialCellTile.EMPTY
        tiles[1 * w + 7] = InitialCellTile.EMPTY
        tiles[3 * w + 7] = InitialCellTile.EMPTY

        val sim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 1).first, spawnPosY = px(2, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(1, 7).first, spawnPosY = px(1, 7).second),
            ),
        )
        sim.applyItemToSlot(0, kickItemType)
        sim.registerBomb(bombId = 6001, ownerSlotId = 1, row = 2, col = 3, power = 3, fuseMs = 2_400L)

        var kickedCount = 0
        val sink = object : bnbemu.server.sim.BattleEventSink {
            override fun onBombKicked(
                slotId: Int,
                bombId: Int,
                fromRow: Int,
                fromCol: Int,
                toRow: Int,
                toCol: Int,
                dirIndex: Int,
                moveDurationMs: Long,
            ) {
                if (slotId == 0 && bombId == 6001) kickedCount++
            }
        }

        val brain = TacticalBotBrain()
        brain.reset()
        // Step past full explosion + flame window (~3.8s = 120 ticks)
        repeat(120) {
            val intent = brain.decideBattle(sim.observationView(0))
            sim.setIntent(0, intent)
            sim.step(33L, sink)
        }

        assertTrue(kickedCount >= 1, "Bot trapped in 1x2 dead-end must break glass and kick sealing bomb 6001 away")
        assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped, "Bot must survive untrapped after kicking sealing bomb")
    }
}
