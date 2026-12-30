package bnbemu.bot

import bnbemu.data.ActiveItemKind
import bnbemu.data.BattleAttrCatalog
import bnbemu.data.BattleItemCategory
import bnbemu.data.InitialCellTile
import bnbemu.data.MapCatalog
import bnbemu.data.TileDirMask
import bnbemu.data.TileKind
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.bot.TacticalBotBrain
import bnbemu.server.bot.control.KinematicSafetyShield
import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.sim.BattleEventSink
import bnbemu.server.sim.BattleSimulation
import bnbemu.server.sim.SimBombTrajectory
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimMatchOutcome
import bnbemu.server.sim.SimSlotSpec
import bnbemu.utils.headless.HeadlessMatchRunner
import bnbemu.utils.headless.HeadlessMatchSpec
import bnbemu.utils.headless.HeadlessSlotConfig
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test

class BotTankTacticsTest {

    private fun px(row: Int, col: Int): Pair<Int, Int> = (col * 40) to (row * 40 + 39)

    private val tankItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { BattleAttrCatalog.shipSpecForItem(it.itemType)?.isTank == true }.itemType
    }

    private val springItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.SPRING }.itemType
    }

    @Test
    fun `Bot prioritizes picking up Tank even while holding SPRING at max speed across barbed wire and never self-blasts off Tank`() {
        // Barrier-separated board (like Camp02): col 5 is full BARBED_WIRE separating team 0 (left) and team 1 (right).
        // Bot at (2,1) already holds SPRING (count=3) and has speedLevel=7 (> tank speedLevel=5).
        // Place Tank item at (2,3) -> Bot must immediately rush and mount Tank, keep SPRING in pocket, and NEVER self-blast dismount!
        val w = 11
        val h = 7
        val tiles = Array(w * h) { idx ->
            val c = idx % w
            if (c == 5) {
                InitialCellTile(
                    kind = TileKind.BARBED_WIRE,
                    passMoveMask = TileDirMask.NONE,
                    passProjectileMask = TileDirMask.ALL,
                    passFlameMask = TileDirMask.ALL,
                )
            } else {
                InitialCellTile.EMPTY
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
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 1).first, spawnPosY = px(2, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(6, 10).first, spawnPosY = px(6, 10).second),
            ),
        )
        sim.applyItemToSlot(0, springItemType)
        sim.slots[0].stats.speedLevel = 7
        assertEquals(ActiveItemKind.SPRING, sim.slots[0].stats.activeItemKind)

        sim.board.addGroundItem(itemSeq = 101, row = 2, col = 3, itemType = tankItemType, nowMs = 0L)

        var dismountedCount = 0
        val sink = object : BattleEventSink {
            override fun onActorDismounted(slotId: Int, posX: Int, posY: Int) {
                if (slotId == 0) dismountedCount++
            }
        }

        val brain = TacticalBotBrain()
        brain.reset()
        var mountedTank = false
        repeat(240) {
            if (!sim.isRideAnimLocked(0)) {
                val intent = brain.decideBattle(sim.observationView(0))
                sim.setIntent(0, intent)
            }
            sim.step(33L, sink)
            if (sim.observationView(0).selfIsTank) {
                mountedTank = true
            }
        }

        assertTrue(mountedTank, "Bot holding SPRING across barbed wire must still pick up Tank at top priority")
        assertTrue(sim.observationView(0).selfIsTank, "Bot must remain mounted on Tank")
        assertEquals(0, dismountedCount, "Tank must NEVER trigger slow-vehicle SELF_BLAST dismount even when base speed > tank speed")
        assertEquals(ActiveItemKind.SPRING, sim.slots[0].stats.activeItemKind, "Mounting Tank preserves pocket SPRING")
    }

    @Test
    fun `Tank aligns aim direction before or during shot and KinematicSafetyShield cancels shot if pullback alters direction`() {
        // 1) Tank facing LEFT (0), enemy across wire to the RIGHT (2): Tank must NEVER fire LEFT into its own back wall!
        val w = 11
        val h = 5
        val tiles = Array(w * h) { idx ->
            val c = idx % w
            if (c == 5) {
                InitialCellTile(
                    kind = TileKind.BARBED_WIRE,
                    passMoveMask = TileDirMask.NONE,
                    passProjectileMask = TileDirMask.ALL,
                    passFlameMask = TileDirMask.ALL,
                )
            } else {
                InitialCellTile.EMPTY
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
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 3).first, spawnPosY = px(2, 3).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(2, 8).first, spawnPosY = px(2, 8).second),
            ),
        )
        sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
        sim.slots[0].stats.bombPower = 3
        sim.slots[0].lastMoveDir = BotMoveDirection.LEFT

        val launchedDirs = mutableListOf<Int>()
        val sink = object : BattleEventSink {
            override fun onBombLaunched(
                slotId: Int,
                bombId: Int,
                originRow: Int,
                originCol: Int,
                landingRow: Int,
                landingCol: Int,
                launchDirIndex: Int,
                power: Int,
            ) {
                if (slotId == 0) launchedDirs += launchDirIndex
            }
        }

        val brain = TacticalBotBrain()
        brain.reset()
        repeat(20) {
            val intent = brain.decideBattle(sim.observationView(0))
            // Verify: when already aligned RIGHT, firing uses move == NONE or RIGHT, never LEFT!
            if (intent.placeBomb) {
                val effectiveDir = if (intent.move != BotMoveDirection.NONE) intent.move else sim.slots[0].lastMoveDir
                assertEquals(BotMoveDirection.RIGHT, effectiveDir, "Tank must only fire toward RIGHT enemy, never backward LEFT")
            }
            sim.setIntent(0, intent)
            sim.step(33L, sink)
        }
        assertTrue(launchedDirs.isNotEmpty(), "Tank must launch at least one cannonball across barbed wire")
        assertTrue(launchedDirs.all { it == BotMoveDirection.RIGHT.dirIndex }, "All launched cannonballs must fly RIGHT (dir=2)")

        // 2) Verify already-aligned Tank fires with move = NONE + placeBomb = true (0px displacement) when optimal
        val simAligned = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        simAligned.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 3).first, spawnPosY = px(2, 3).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(2, 8).first, spawnPosY = px(2, 8).second),
            ),
        )
        simAligned.setRiding(0, riding = true, vehicleItemType = tankItemType)
        simAligned.slots[0].stats.bombPower = 3
        simAligned.slots[0].lastMoveDir = BotMoveDirection.RIGHT
        val alignedBrain = TacticalBotBrain().also { it.reset() }
        val firstIntent = alignedBrain.decideBattle(simAligned.observationView(0))
        assertTrue(firstIntent.placeBomb, "Already-aligned tank should fire immediately")
        assertEquals(BotMoveDirection.NONE, firstIntent.move, "Already-aligned tank must fire with move = NONE (zero displacement)")

        // 3) KinematicSafetyShield orientation integrity lock:
        //    Tank at (2,3) facing RIGHT proposes (move = RIGHT, placeBomb = true), while (2,4) is on active flame so shield pulls back LEFT (0)!
        simAligned.explodeAt(centerRow = 2, centerCol = 4, power = 1, nowMs = 0L, ownerSlotId = 1)
        val obsDanger = simAligned.observationView(0)
        val hazDanger = BotHazardModel().also { assertTrue(it.build(obsDanger)) }
        val shield = KinematicSafetyShield()
        shield.filter(
            obs = obsDanger,
            hazard = hazDanger,
            selfRow = 2,
            selfCol = 3,
            selfPosX = px(2, 3).first,
            selfPosY = px(2, 3).second,
            selfRemSubPx = 0L,
            speedLevel = 5,
            canPassBox = false,
            invulnEndMs = 0,
            proposedDirIdx = 2, // RIGHT (into active flame at (2,4))
            proposedPlaceBomb = true,
            alreadyUsingActiveItem = false,
        )
        assertFalse(
            shield.outPlaceBomb,
            "KinematicSafetyShield must cancel outPlaceBomb when overriding tank move direction away from expected aimDir",
        )
    }

    @Test
    fun `Tank executes cross-wire volley kill, pin instant-blast snipe with half-body dodge, anti-suicide pin veto, and 0-dist box farm`() {
        // 1) Cross-wire tracking & volley on Camp02-like barrier arena: Tank tracks enemy row and traps enemy across wire
        run {
            val w = 11
            val h = 7
            val tiles = Array(w * h) { idx ->
                val r = idx / w
                val c = idx % w
                when {
                    r == 0 || r == h - 1 || c == 0 || c == w - 1 -> InitialCellTile(TileKind.WALL)
                    c == 5 -> InitialCellTile(
                        kind = TileKind.BARBED_WIRE,
                        passMoveMask = TileDirMask.NONE,
                        passProjectileMask = TileDirMask.ALL,
                        passFlameMask = TileDirMask.ALL,
                    )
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
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(1, 2).first, spawnPosY = px(1, 2).second),
                    // Stationary target enemy across barbed wire in narrow right pocket at (4,9)
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(4, 9).first, spawnPosY = px(4, 9).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 4

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(180) {
                if (sim.slots[1].isTrapped) return@repeat
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertTrue(sim.slots[1].isTrapped, "Tank must maneuver along barbed wire to enemy row and trap enemy across wire")
            assertTrue(sim.observationView(0).selfIsTank && !sim.slots[0].isTrapped)
        }

        // 2a) Pin instant-blast snipe (< 400ms) + half-body dodge when close to pin with orthogonal safe neighbor:
        //     Tank at (2,2), safe side cell (3,2) open (all other sides walled so Tank cannot move further away),
        //     pin at (2,4), enemy at (2,6) within power=3 of pin!
        //     Shooting pin from center of (2,2) hits (2,2) in 90+90=180ms; Tank uses half-body lean toward (3,2) to snipe enemy unscathed!
        run {
            val w = 9
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            for (c in 2..7) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[2 * w + 4] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
            tiles[3 * w + 2] = InitialCellTile.EMPTY // Safe perpendicular neighbor for half-body dodge / side retreat

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 2).first, spawnPosY = px(2, 2).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(2, 6).first, spawnPosY = px(2, 6).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 3

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(40) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertTrue(sim.slots[1].isTrapped, "Tank must snipe enemy via fixed pin instant-blast")
            assertTrue(sim.observationView(0).selfIsTank && !sim.slots[0].isTrapped, "Tank must remain mounted and unharmed via half-body / side retreat")
        }

        // 2b) Suicidal close-pin veto: 1-wide sealed dead-end (2,2)..(2,6) with pin at (2,3) and NO orthogonal or rear escape!
        //     Shooting RIGHT hits pin (2,3) in 150ms and blasts (2,2) with nowhere to lean or run -> Tank MUST NOT fire!
        run {
            val w = 8
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            for (c in 2..6) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[2 * w + 3] = InitialCellTile(TileKind.EMPTY, isPinTile = true)

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 2).first, spawnPosY = px(2, 2).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(2, 5).first, spawnPosY = px(2, 5).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 3
            sim.slots[0].lastMoveDir = BotMoveDirection.RIGHT

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(20) {
                val intent = brain.decideBattle(sim.observationView(0))
                assertFalse(intent.placeBomb, "Tank boxed in 1px next to pin with zero escape must veto suicidal pin shot")
                sim.setIntent(0, intent)
                sim.step(33L)
            }
            assertTrue(sim.observationView(0).selfIsTank)
        }

        // 3) Mode 2: 0-distance degenerate foot bomb when sealed in by destructible BOXes
        run {
            val w = 9
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            tiles[2 * w + 1] = InitialCellTile.EMPTY
            tiles[2 * w + 2] = InitialCellTile.EMPTY
            tiles[1 * w + 1] = InitialCellTile.EMPTY
            tiles[2 * w + 3] = InitialCellTile(TileKind.BOX, durability = 1)
            for (c in 4..7) tiles[2 * w + c] = InitialCellTile.EMPTY

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 2).first, spawnPosY = px(2, 2).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = false, spawnPosX = px(2, 7).first, spawnPosY = px(2, 7).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 2

            var boxesBroken = 0
            val sink = object : BattleEventSink {
                override fun onBoxDestroyed(row: Int, col: Int, revealedItemSeq: Int, revealedItemType: Int, ownerSlotId: Int) {
                    boxesBroken++
                }
            }
            val brain = TacticalBotBrain().also { it.reset() }
            repeat(120) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.step(33L, sink)
            }
            assertTrue(boxesBroken >= 1, "Tank sealed by adjacent BOX must use 0-distance foot bomb mode to clear boxes")
            assertTrue(sim.observationView(0).selfIsTank && !sim.slots[0].isTrapped)
        }
    }

    @Test
    fun `Walking Bot actively half-body blocks enemy Tank cross-wire volley, retreats safely, and refuses pin-ray block`() {
        // 1) Enemy Tank at (2,3) facing RIGHT across BARBED_WIRE at (2,4) into our corridor (2,5..9),
        //    with safe retreat row (3,5..9) open below!
        //    Enemy Tank already fired 1 cannonball to (2,9) and still has spare capacity (maxBomb >= 6).
        //    Our walking Bot starts at (3,5) -> must step half-body into (2,5) (right behind wire!),
        //    causing the enemy Tank's next shot from (2,3) to bounce back onto (2,3) on the enemy's own side!
        val w = 11
        val h = 6
        val tiles = Array(w * h) { idx ->
            val r = idx / w
            val c = idx % w
            when {
                r == 0 || r == h - 1 || c == 0 || c == w - 1 -> InitialCellTile(TileKind.WALL)
                c == 4 -> InitialCellTile(
                    kind = TileKind.BARBED_WIRE,
                    passMoveMask = TileDirMask.NONE,
                    passProjectileMask = TileDirMask.ALL,
                    passFlameMask = TileDirMask.ALL,
                )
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
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(3, 5).first, spawnPosY = px(3, 5).second),
                SimSlotSpec(slotId = 1, teamId = 1, spawnPosX = px(2, 3).first, spawnPosY = px(2, 3).second),
            ),
        )
        sim.setRiding(1, riding = true, vehicleItemType = tankItemType)
        sim.slots[1].stats.bombPower = 2
        sim.slots[1].lastMoveDir = BotMoveDirection.RIGHT
        // Enemy tank already has 1 active cannonball deep at (2,9)
        sim.registerBomb(bombId = 7001, ownerSlotId = 1, row = 2, col = 9, power = 2, fuseMs = 2_600L)

        val brain = TacticalBotBrain().also { it.reset() }
        var enteredEdgePeekBlock = false
        repeat(18) { step ->
            sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
            // Enemy tank fires a 2nd shot at step 10 once our Bot is in position
            sim.setIntent(1, BotMoveDirection.NONE, placeBomb = (step == 10))
            sim.step(33L)
            val s0 = sim.slots[0]
            if (SimBombTrajectory.isActorBoxBlockingStep(s0.posX, s0.posY, 2, 4, 2, 5)) {
                enteredEdgePeekBlock = true
                // Bot center stays inside safe neighbor row 3 without stepping into ray cell (2,5)
                assertEquals(3, s0.gridRow, "Bot center should stay in safe neighbor row 3 (got row=${s0.gridRow}, posY=${s0.posY})")
                if (step <= 10) {
                    assertEquals(5, s0.gridCol, "Bot center should stay in col 5 while blocking (got col=${s0.gridCol}, posX=${s0.posX})")
                }
                // Strictly 0 px² flame overlap with ray cell (2,5)
                val rayOverlap = SimConfig.flameOverlapArea(s0.posX, s0.posY, h, w) { r, c -> r == 2 && c == 5 }
                assertEquals(
                    0,
                    rayOverlap,
                    "Edge-peek block from below should have 0 px² flame overlap with ray cell (2,5) (got posY=${s0.posY}, overlap=$rayOverlap)",
                )
            }
        }
        assertTrue(enteredEdgePeekBlock, "Walking Bot must edge-peek from (3,5) to block enemy tank volley entering (2,5)")
        assertTrue(
            sim.hasActiveBombAt(2, 3),
            "Enemy tank shot across wire blocked by Bot at (2,5) must be bounced back onto enemy's own cell (2,3)",
        )

        // Continue running through explosions to verify 100% safe side retreat and zero self-trap
        repeat(110) {
            sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
            sim.setIntent(1, BotMoveDirection.LEFT, placeBomb = false)
            sim.step(33L)
        }
        assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped, "Walking Bot must retreat unharmed after body-blocking")

        // 2) Pin instant-blast veto: if (2,3) or ray before stoppedCell has a fixed pin tile, Bot must NOT step into (2,5) to block!
        val pinTiles = tiles.copyOf()
        pinTiles[2 * w + 5] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
        val pinSim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        pinSim.reset(
            initialTiles = pinTiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(3, 5).first, spawnPosY = px(3, 5).second),
                SimSlotSpec(slotId = 1, teamId = 1, spawnPosX = px(2, 3).first, spawnPosY = px(2, 3).second),
            ),
        )
        pinSim.setRiding(1, riding = true, vehicleItemType = tankItemType)
        pinSim.slots[1].stats.bombPower = 3
        pinSim.slots[1].lastMoveDir = BotMoveDirection.RIGHT
        pinSim.registerBomb(bombId = 7002, ownerSlotId = 1, row = 2, col = 9, power = 2, fuseMs = 2_600L)

        val pinBrain = TacticalBotBrain().also { it.reset() }
        repeat(15) {
            pinSim.setIntent(0, pinBrain.decideBattle(pinSim.observationView(0)))
            pinSim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
            pinSim.step(33L)
            val s0 = pinSim.slots[0]
            assertFalse(
                (s0.gridRow == 2 && s0.gridCol == 5) ||
                    SimBombTrajectory.isActorBoxBlockingStep(s0.posX, s0.posY, 2, 4, 2, 5),
                "Bot must strictly refuse body-blocking on a fixed pin tile ray (posX=${s0.posX}, posY=${s0.posY})",
            )
        }
    }

    @Test
    fun `TacticalBotBrain outperforms legacy baseline across tank maps Camp01, Camp02, Camp04, and Camp08 in 1v1 and 2v2`() {
        val specs1v1 = mutableListOf<HeadlessMatchSpec>()
        val maps = listOf("Camp01", "Camp02", "Camp04", "Camp08")
        for (mapName in maps) {
            for (seed in 1..3) {
                // Side A: tactical = team 0, legacy = team 1
                specs1v1 += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                    ),
                    seed = seed * 101,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
                // Side B (swapped spawns): legacy = team 0, tactical = team 1
                specs1v1 += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { TacticalBotBrain() }),
                    ),
                    seed = seed * 101,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
            }
        }

        val summary1v1 = HeadlessMatchRunner.runBatch(specs1v1)
        var newWins1v1 = 0
        var legacyWins1v1 = 0
        summary1v1.results.forEachIndexed { idx, res ->
            val newTeam = if (idx % 2 == 0) 0 else 1
            val legTeam = 1 - newTeam
            when (val out = res.outcome) {
                is SimMatchOutcome.TeamWin -> {
                    if (out.teamId == newTeam) newWins1v1++
                    else if (out.teamId == legTeam) legacyWins1v1++
                }
                SimMatchOutcome.Draw -> Unit
            }
        }
        println("[Tank 1v1 A/B] Camp01/02/04/08 newWins=$newWins1v1, legacyWins=$legacyWins1v1, draws=${summary1v1.draws}")
        assertTrue(
            newWins1v1 > legacyWins1v1,
            "New TacticalBotBrain with tank support must beat legacy on 1v1 tank maps (newWins=$newWins1v1 vs legacyWins=$legacyWins1v1, draws=${summary1v1.draws})",
        )

        val specs2v2 = mutableListOf<HeadlessMatchSpec>()
        for (mapName in maps) {
            for (seed in 1..2) {
                specs2v2 += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 1, teamId = 0, brainFactory = { TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 2, teamId = 1, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 3, teamId = 1, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                    ),
                    seed = seed * 211,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
                specs2v2 += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 1, teamId = 0, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 2, teamId = 1, brainFactory = { TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 3, teamId = 1, brainFactory = { TacticalBotBrain() }),
                    ),
                    seed = seed * 211,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
            }
        }
        val summary2v2 = HeadlessMatchRunner.runBatch(specs2v2)
        var newWins2v2 = 0
        var legacyWins2v2 = 0
        summary2v2.results.forEachIndexed { idx, res ->
            val newTeam = if (idx % 2 == 0) 0 else 1
            val legTeam = 1 - newTeam
            when (val out = res.outcome) {
                is SimMatchOutcome.TeamWin -> {
                    if (out.teamId == newTeam) newWins2v2++
                    else if (out.teamId == legTeam) legacyWins2v2++
                }
                SimMatchOutcome.Draw -> Unit
            }
        }
        println("[Tank 2v2 A/B] Camp01/02/04/08 newWins=$newWins2v2, legacyWins=$legacyWins2v2, draws=${summary2v2.draws}")
        assertTrue(
            newWins2v2 > legacyWins2v2,
            "New TacticalBotBrain with tank support must beat legacy on 2v2 tank maps (newWins=$newWins2v2 vs legacyWins=$legacyWins2v2, draws=${summary2v2.draws})",
        )
    }

    @Test
    fun `Tank eliminates all 4 categories of firing, muzzle-dwell, half-body, and cell-border oscillations`() {
        // 1) Category 1: Near-pin shot (<= 900ms PULLBACK_TRIGGER_MS on simHazard) with rear escape open:
        //    Already-aligned tank must fire on frame 0 (move = NONE, placeBomb = true) without KinematicSafetyShield
        //    cancelling outPlaceBomb and pulling back into a 30Hz LEFT <-> RIGHT deadlock, then escape cleanly.
        run {
            val w = 10
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            // 1-wide corridor (2,1..8): pin at (2,2) (power=3 reaches (2,5) at <=300ms <= 900ms PULLBACK_TRIGGER_MS),
            // enemy at (2,1), tank at (2,5) facing LEFT with rear escape (2,6..8) open!
            for (c in 1..8) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[2 * w + 2] = InitialCellTile(TileKind.EMPTY, isPinTile = true)

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = 197, spawnPosY = px(2, 5).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(2, 1).first, spawnPosY = px(2, 1).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 3
            sim.slots[0].lastMoveDir = BotMoveDirection.LEFT

            val brain = TacticalBotBrain().also { it.reset() }
            val first = brain.decideBattle(sim.observationView(0))
            assertTrue(first.placeBomb, "Aligned tank with valid rear escape must fire at pin immediately without shield cancellation")
            assertEquals(BotMoveDirection.NONE, first.move, "Aligned tank must fire with zero-displacement move = NONE")
            sim.setIntent(0, first)
            sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
            sim.step(33L)

            var flipsDuringEscape = 0
            var prevDir = -1
            repeat(20) {
                val intent = brain.decideBattle(sim.observationView(0))
                val d = BotHazardModel.dirToIndex(intent.move)
                if (d in 0..3) {
                    if (prevDir in 0..3 && d == BotHazardModel.oppositeDirIndex(prevDir)) {
                        flipsDuringEscape++
                    }
                    prevDir = d
                }
                sim.setIntent(0, intent)
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertEquals(0, flipsDuringEscape, "Tank retreating from close pin shot must not oscillate")
            assertTrue(sim.slots[1].isTrapped, "Pin shot must trap enemy")
            assertTrue(sim.observationView(0).selfIsTank && !sim.slots[0].isTrapped, "Tank must survive close pin shot unscathed")
        }

        // 2) Category 2: Multi-round rapid volley across 90ms muzzle-dwell window:
        //    Tank at (1,0) facing UP turns RIGHT (+5px) to fire round 1, then MUST hold move = NONE & facing = RIGHT
        //    through every 90ms pendingLaunch dwell and fire rounds 2..3 with move = NONE (zero 4-tick +5px/-5px twitch).
        run {
            val w = 12
            val h = 6
            val tiles = Array(w * h) { idx ->
                val r = idx / w
                val c = idx % w
                when {
                    c == 5 -> InitialCellTile(
                        kind = TileKind.BARBED_WIRE,
                        passMoveMask = TileDirMask.NONE,
                        passProjectileMask = TileDirMask.ALL,
                        passFlameMask = TileDirMask.ALL,
                    )
                    r == 0 || r == h - 1 -> InitialCellTile(TileKind.WALL)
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
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = 2, spawnPosY = 75),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(1, 9).first, spawnPosY = px(1, 9).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombCapacity = 4
            sim.slots[0].stats.bombPower = 3
            sim.slots[0].lastMoveDir = BotMoveDirection.UP

            val brain = TacticalBotBrain().also { it.reset() }
            var shotsFired = 0
            var backwardPullbacks = 0
            repeat(18) {
                val obs = sim.observationView(0)
                val intent = brain.decideBattle(obs)
                if (intent.placeBomb) {
                    shotsFired++
                    if (shotsFired >= 2) {
                        assertEquals(
                            BotMoveDirection.NONE,
                            intent.move,
                            "Follow-up volley shots must preserve RIGHT facing and fire with move = NONE (shot #$shotsFired)",
                        )
                    }
                } else if (shotsFired in 1..2 && obs.selfGridRow == 1 && obs.selfGridCol == 0 && intent.move == BotMoveDirection.LEFT) {
                    backwardPullbacks++
                }
                sim.setIntent(0, intent)
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertTrue(shotsFired >= 2, "Tank must fire multi-round volley across barbed wire (shotsFired=$shotsFired)")
            assertEquals(0, backwardPullbacks, "Tank must never pull back LEFT onto cruise rail during 90ms muzzle-dwell volley")
        }

        // 3) Category 4: Just-crossed cell border turn protection:
        //    Tank at x=376 (just 4px inside col 9 from col 10, facing LEFT) wanting to shoot RIGHT from (2,9)
        //    must step deeper into (2,9) before turning RIGHT, never stepping back out into (2,10) in a border loop.
        run {
            val w = 15
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            for (c in 8..13) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[1 * w + 9] = InitialCellTile.EMPTY
            tiles[3 * w + 9] = InitialCellTile.EMPTY
            tiles[2 * w + 10] = InitialCellTile(
                kind = TileKind.BARBED_WIRE,
                passMoveMask = TileDirMask.NONE,
                passProjectileMask = TileDirMask.ALL,
                passFlameMask = TileDirMask.ALL,
            )
            // Make (2,10) walkable on left half? Actually if (2,10) is empty and wire is at (2,11), tank can cross (2,10)<->(2,9)!
            tiles[2 * w + 10] = InitialCellTile.EMPTY
            tiles[2 * w + 11] = InitialCellTile(
                kind = TileKind.BARBED_WIRE,
                passMoveMask = TileDirMask.NONE,
                passProjectileMask = TileDirMask.ALL,
                passFlameMask = TileDirMask.ALL,
            )

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = 376, spawnPosY = px(2, 9).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(2, 13).first, spawnPosY = px(2, 13).second),
                ),
            )
            sim.setRiding(0, riding = true, vehicleItemType = tankItemType)
            sim.slots[0].stats.bombPower = 3
            sim.slots[0].lastMoveDir = BotMoveDirection.LEFT

            val brain = TacticalBotBrain().also { it.reset() }
            var fired = false
            var borderCrossings = 0
            var prevCol = sim.slots[0].gridCol
            repeat(15) {
                val intent = brain.decideBattle(sim.observationView(0))
                if (intent.placeBomb) fired = true
                sim.setIntent(0, intent)
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
                val curCol = sim.slots[0].gridCol
                if (curCol != prevCol && !fired) borderCrossings++
                prevCol = curCol
            }
            assertTrue(fired, "Tank entering firing cell near border must align and fire")
            assertTrue(borderCrossings <= 1, "Tank must not ping-pong across cell border before firing (crossings=$borderCrossings)")
        }

        // 4) 40-match BattleSimulation regression audit (Camp01/02/04/08, 20 pre-mounted + 20 natural pickup, 1500 ticks):
        //    Guards against reintroducing 30Hz fire/shield seizures (seizure baseline pre=2092 / maxStreak=97;
        //    under 1800ms unactivated + 2000ms landing fuse tank physics, healthy baseline is pre~797 / nat~183 ->
        //    guard pre < 950 / maxStreak <= 16 and natural < 240 / maxStreak <= 14).
        val maps = listOf("Camp01", "Camp02", "Camp04", "Camp08")
        val slotSpecs = listOf(
            SimSlotSpec(slotId = 0, teamId = 0),
            SimSlotSpec(slotId = 1, teamId = 0),
            SimSlotSpec(slotId = 2, teamId = 1),
            SimSlotSpec(slotId = 3, teamId = 1),
        )

        fun runSuite(preMounted: Boolean): Triple<Int, Int, Int> {
            var totalExtraFlips = 0
            var rapid30HzFlips = 0
            var maxObservedStreak = 0

            for (mapName in maps) {
                val tpl = MapCatalog.byName[mapName]!!
                val mapId = MapCatalog.refByName(mapName)?.mapId ?: 0
                for (seed in 1..5) {
                    val sim = BattleSimulation(
                        width = tpl.width,
                        height = tpl.height,
                        mapId = mapId,
                        config = SimConfig(matchTimeoutMs = 180_000L, gameOverDelayMs = 0L),
                    )
                    sim.resetFromMapTemplate(
                        template = tpl,
                        slotSpecs = slotSpecs,
                        randomSeed = seed,
                        mapId = mapId,
                        config = sim.config,
                        startNowMs = 0L,
                    )
                    if (preMounted) {
                        for (s in 0..3) {
                            sim.setRiding(s, riding = true, vehicleItemType = tankItemType)
                        }
                    }
                    val brains = Array(4) { TacticalBotBrain().also { it.reset() } }

                    val lastMoveDir = IntArray(4) { -1 }
                    val lastMoveTick = IntArray(4) { -100 }
                    val anchorX = IntArray(4) { Int.MIN_VALUE }
                    val anchorY = IntArray(4) { Int.MIN_VALUE }
                    val flipStreak = IntArray(4)

                    fun flushEp(s: Int) {
                        if (flipStreak[s] > maxObservedStreak) {
                            maxObservedStreak = flipStreak[s]
                        }
                        flipStreak[s] = 0
                    }

                    for (t in 0 until 1_500) {
                        if (sim.isFinished) break
                        for (s in 0..3) {
                            val slot = sim.slots[s]
                            if (!slot.isAlive || slot.isRideAnimLocked(sim.nowMs) ||
                                slot.isReleaseAnimLocked(sim.nowMs) || slot.isSpringJumping(sim.nowMs)
                            ) {
                                flushEp(s)
                                lastMoveDir[s] = -1
                                continue
                            }
                            if (slot.isTrapped && slot.stats.activeItemKind != ActiveItemKind.NEEDLE) {
                                flushEp(s)
                                lastMoveDir[s] = -1
                                continue
                            }
                            val obs = sim.observationView(s)
                            val wasTank = obs.selfIsTank
                            val px0 = obs.selfPosX
                            val py0 = obs.selfPosY
                            val intent = brains[s].decideBattle(obs)
                            sim.setIntent(s, intent)

                            if (!wasTank) {
                                flushEp(s)
                                lastMoveDir[s] = -1
                            } else {
                                val d = BotHazardModel.dirToIndex(intent.move)
                                if (intent.placeBomb) {
                                    flushEp(s)
                                    if (d in 0..3) {
                                        lastMoveDir[s] = d
                                        lastMoveTick[s] = t
                                        anchorX[s] = px0
                                        anchorY[s] = py0
                                    }
                                } else if (d in 0..3) {
                                    val prevD = lastMoveDir[s]
                                    val dtTicks = t - lastMoveTick[s]
                                    val distAnchor = if (anchorX[s] == Int.MIN_VALUE) 999 else kotlin.math.abs(px0 - anchorX[s]) + kotlin.math.abs(py0 - anchorY[s])
                                    if (prevD in 0..3 && d == BotHazardModel.oppositeDirIndex(prevD) && dtTicks <= 6 && distAnchor <= 24) {
                                        flipStreak[s]++
                                        if (flipStreak[s] > maxObservedStreak) {
                                            maxObservedStreak = flipStreak[s]
                                        }
                                        if (flipStreak[s] >= 2) {
                                            totalExtraFlips++
                                            if (dtTicks == 1) rapid30HzFlips++
                                        }
                                    } else if (prevD in 0..3 && d == BotHazardModel.oppositeDirIndex(prevD)) {
                                        flushEp(s)
                                        flipStreak[s] = 1
                                        anchorX[s] = px0
                                        anchorY[s] = py0
                                    } else if (d != prevD || distAnchor > 24 || dtTicks > 6) {
                                        flushEp(s)
                                        anchorX[s] = px0
                                        anchorY[s] = py0
                                    }
                                    lastMoveDir[s] = d
                                    lastMoveTick[s] = t
                                }
                            }
                        }
                        sim.step(33L)
                    }
                    for (s in 0..3) flushEp(s)
                }
            }
            return Triple(totalExtraFlips, rapid30HzFlips, maxObservedStreak)
        }

        val (preFlips, preRapid, preMaxStreak) = runSuite(preMounted = true)
        val (natFlips, natRapid, natMaxStreak) = runSuite(preMounted = false)
        println("[TankOscAudit] pre=(flips=$preFlips, rapid=$preRapid, maxStreak=$preMaxStreak) nat=(flips=$natFlips, rapid=$natRapid, maxStreak=$natMaxStreak)")
        assertTrue(
            preFlips < 950 && preMaxStreak <= 16,
            "Pre-mounted tank 20-match oscillation audit exceeded regression threshold (flips=$preFlips, maxStreak=$preMaxStreak)",
        )
        assertTrue(
            natFlips < 240 && natMaxStreak <= 14,
            "Natural tank 20-match oscillation audit exceeded regression threshold (flips=$natFlips, maxStreak=$natMaxStreak)",
        )
    }
}
