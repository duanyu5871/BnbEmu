package bnbemu.bot

import bnbemu.data.BattleAttrCatalog
import bnbemu.data.BattleItemCategory
import bnbemu.data.InitialCellTile
import bnbemu.data.TileDirMask
import bnbemu.data.TileKind
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.bot.TacticalBotBrain
import bnbemu.server.bot.TacticalParams
import bnbemu.server.sim.BattleEventSink
import bnbemu.server.sim.BattleSimulation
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

class BotActiveBombKickTest {

    private fun px(row: Int, col: Int): Pair<Int, Int> = (col * 40) to (row * 40 + 39)

    private val kickItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.KICK }.itemType
    }

    private val redDevilItemType: Int by lazy {
        BattleAttrCatalog.itemSpecs.first { it.category == BattleItemCategory.RED_DEVIL }.itemType
    }

    private fun penetrableBarbedWire(): InitialCellTile = InitialCellTile(
        kind = TileKind.BARBED_WIRE,
        passMoveMask = TileDirMask.NONE,
        passProjectileMask = TileDirMask.ALL,
        passFlameMask = TileDirMask.ALL,
    )

    @Test
    fun `Bot executes two-bomb pin-chain half-body combo across all 4 kick directions and walled rear corners unscathed`() {
        // Test all 4 orientations (kickDir = UP, DOWN, LEFT, RIGHT) and both d=1 (adjacent pin, ~150-180ms instant blast!)
        // and d=2 (walled C_rear_side requiring pure L-turn forward + half-body after 90ms release).
        data class ComboCase(
            val name: String,
            val pinR: Int,
            val pinC: Int,
            val frontR: Int,
            val frontC: Int,
            val rearR: Int,
            val rearC: Int,
            val sideR: Int,
            val sideC: Int,
            val wireR: Int,
            val wireC: Int,
            val enemyR: Int,
            val enemyC: Int,
            val wallRearSide: Boolean,
            val speedLevel: Int,
            val power: Int,
        )

        val cases = listOf(
            // 1) Kick UP into adjacent pin (d = 1, 90ms dwell + 90ms slide = 180ms!), enemy across vertical barbed wire to the RIGHT on rear row
            ComboCase(
                name = "UP_d1_preLean",
                pinR = 2, pinC = 4,
                frontR = 3, frontC = 4,
                rearR = 4, rearC = 4,
                sideR = 3, sideC = 3,
                wireR = 4, wireC = 6,
                enemyR = 4, enemyC = 7,
                wallRearSide = false,
                speedLevel = 6, // 180ms UP d=1 with open rear-side burning requires >= 6 (speed 5 is physically <20px and correctly vetoed!)
                power = 3,
            ),
            // 1b) Base Dao speed 5 kicks UP into d = 2 pin (90ms dwell + 150ms slide = 240ms) with half-body dodge
            ComboCase(
                name = "UP_d2_baseSpeed5",
                pinR = 1, pinC = 4,
                frontR = 3, frontC = 4,
                rearR = 4, rearC = 4,
                sideR = 3, sideC = 3,
                wireR = 4, wireC = 6,
                enemyR = 4, enemyC = 7,
                wallRearSide = false,
                speedLevel = 5,
                power = 4,
            ),
            // 2) Kick UP into d = 2 pin with C_rear_side WALLED (must step forward into C_front after 90ms then half-body LEFT)
            ComboCase(
                name = "UP_d2_walledRear",
                pinR = 1, pinC = 4,
                frontR = 3, frontC = 4,
                rearR = 4, rearC = 4,
                sideR = 3, sideC = 3,
                wireR = 4, wireC = 6,
                enemyR = 4, enemyC = 7,
                wallRearSide = true,
                speedLevel = 8,
                power = 4,
            ),
            // 3) Kick DOWN into d = 1 pin (150ms!), enemy across vertical barbed wire to the RIGHT on rear row
            ComboCase(
                name = "DOWN_d1_preLean",
                pinR = 6, pinC = 4,
                frontR = 5, frontC = 4,
                rearR = 4, rearC = 4,
                sideR = 5, sideC = 3,
                wireR = 4, wireC = 6,
                enemyR = 4, enemyC = 7,
                wallRearSide = false,
                speedLevel = 6,
                power = 3,
            ),
            // 4) Kick LEFT into d = 1 pin (150ms!), enemy across horizontal barbed wire ABOVE on rear col (like Camp01!)
            ComboCase(
                name = "LEFT_d1_Camp01Style",
                pinR = 5, pinC = 3,
                frontR = 5, frontC = 4,
                rearR = 5, rearC = 5,
                sideR = 6, sideC = 4, // DOWN half-body (0..9px overlap, fastest dodge!)
                wireR = 3, wireC = 5,
                enemyR = 2, enemyC = 5,
                wallRearSide = false,
                speedLevel = 5,
                power = 3,
            ),
            // 5) Kick RIGHT through barbed wire into pin (Camp04 row-2 style!) chaining rear bomb DOWN into orthogonal enemy
            ComboCase(
                name = "RIGHT_d2_Camp04AcrossWirePin",
                pinR = 3, pinC = 7,
                frontR = 3, frontC = 5,
                rearR = 3, rearC = 4,
                sideR = 4, sideC = 5,
                wireR = 5, wireC = 4,
                enemyR = 6, enemyC = 4,
                wallRearSide = true,
                speedLevel = 7,
                power = 3,
            ),
        )

        for (tc in cases) {
            val w = 11
            val h = 9
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }

            // Carve pin -> front -> rear ray
            val rayDr = (tc.rearR - tc.frontR).coerceIn(-1, 1)
            val rayDc = (tc.rearC - tc.frontC).coerceIn(-1, 1)
            var cr = tc.pinR
            var cc = tc.pinC
            while (true) {
                tiles[cr * w + cc] = InitialCellTile.EMPTY
                if (cr == tc.rearR && cc == tc.rearC) break
                cr += rayDr
                cc += rayDc
            }
            tiles[tc.pinR * w + tc.pinC] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
            if (tc.name == "RIGHT_d2_Camp04AcrossWirePin") {
                // Barbed wire right between C_front (3,5) and Pin (3,7) at (3,6), just like Camp04!
                tiles[3 * w + 6] = penetrableBarbedWire()
            }

            // Carve safe orthogonal side pocket adjacent to C_front
            tiles[tc.sideR * w + tc.sideC] = InitialCellTile.EMPTY
            val rearSideR = tc.rearR + (tc.sideR - tc.frontR)
            val rearSideC = tc.rearC + (tc.sideC - tc.frontC)
            if (!tc.wallRearSide) {
                tiles[rearSideR * w + rearSideC] = InitialCellTile.EMPTY
            }

            // Carve orthogonal blast line from C_rear through barbed wire to enemy pocket
            val eDr = (tc.enemyR - tc.rearR).coerceIn(-1, 1)
            val eDc = (tc.enemyC - tc.rearC).coerceIn(-1, 1)
            var er = tc.rearR
            var ec = tc.rearC
            while (er != tc.enemyR || ec != tc.enemyC) {
                er += eDr
                ec += eDc
                tiles[er * w + ec] = if (er == tc.wireR && ec == tc.wireC) {
                    penetrableBarbedWire()
                } else {
                    InitialCellTile.EMPTY
                }
            }

            // Spawn Bot 1 cell away (at C_rear or C_front) so we test full Stage A -> Stage B -> Stage C
            val startR = if (tc.wallRearSide) tc.frontR else tc.rearR
            val startC = if (tc.wallRearSide) tc.frontC else tc.rearC

            val sim = BattleSimulation(
                width = w,
                height = h,
                config = SimConfig(enableAutoOutcome = false),
            )
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(startR, startC).first, spawnPosY = px(startR, startC).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(tc.enemyR, tc.enemyC).first, spawnPosY = px(tc.enemyR, tc.enemyC).second),
                ),
            )
            sim.applyItemToSlot(0, kickItemType)
            sim.slots[0].stats.bombCapacity = 3
            sim.slots[0].stats.bombPower = tc.power
            sim.slots[0].stats.speedLevel = tc.speedLevel

            val placedCells = mutableListOf<Pair<Int, Int>>()
            var kicksCount = 0
            var enemyTrappedAtMs = -1L
            val sink = object : BattleEventSink {
                override fun onBombPlaced(slotId: Int, bombId: Int, row: Int, col: Int, power: Int) {
                    if (slotId == 0) placedCells += (row to col)
                }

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
                    if (slotId == 0 && fromRow == tc.frontR && fromCol == tc.frontC) {
                        kicksCount++
                    }
                }

                override fun onActorTrapped(slotId: Int, posX: Int, posY: Int, attackerSlotId: Int) {
                    if (slotId == 1 && enemyTrappedAtMs < 0L) {
                        enemyTrappedAtMs = sim.nowMs
                    }
                }
            }

            val brain = TacticalBotBrain().also { it.reset() }
            // Run 55 ticks (~1.8s << 2.8s normal bomb fuse, proving explosion WAS pin-chained!) through full 570ms flame end
            repeat(55) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L, sink)
            }

            assertTrue(
                placedCells.contains(tc.frontR to tc.frontC),
                "[${tc.name}] Bot must place front bomb at (${tc.frontR},${tc.frontC}), placed=$placedCells",
            )
            assertTrue(
                placedCells.contains(tc.rearR to tc.rearC),
                "[${tc.name}] Bot must retreat and place rear bomb at (${tc.rearR},${tc.rearC}), placed=$placedCells",
            )
            assertTrue(kicksCount >= 1, "[${tc.name}] Bot must kick front bomb toward pin")
            assertTrue(
                sim.slots[1].isTrapped && enemyTrappedAtMs in 1L..1_100L,
                "[${tc.name}] Rear bomb must instantly chain-detonate via pin (< 1100ms << 2800ms fuse) and trap orthogonal enemy (trapped=${sim.slots[1].isTrapped}, at=${enemyTrappedAtMs}ms)",
            )
            assertTrue(
                sim.slots[0].isAlive && !sim.slots[0].isTrapped,
                "[${tc.name}] Bot must survive pin-chain explosion completely unscathed via half-body dodge (pos=(${sim.slots[0].posX},${sim.slots[0].posY}))",
            )
        }
    }

    @Test
    fun `Bot navigates from distant cell to pin-chain lane via kick potential field and executes combo`() {
        // Camp08-like divided board: col 6 is full BARBED_WIRE separating left (cols 1..5) and right (cols 7..11).
        // Pin at (2,4), enemy across wire at (4,8). Bot starts far away at (9,1) (8+ steps from (3,4))!
        val w = 13
        val h = 11
        val tiles = Array(w * h) { idx ->
            val r = idx / w
            val c = idx % w
            when {
                r == 0 || r == h - 1 || c == 0 || c == w - 1 -> InitialCellTile(TileKind.WALL)
                c == 6 -> penetrableBarbedWire()
                r == 2 && c == 4 -> InitialCellTile(TileKind.EMPTY, isPinTile = true)
                else -> InitialCellTile.EMPTY
            }
        }
        // Block direct row-2 enemy exposure so only chaining from (4,4) hits enemy at (4,8)
        for (r in 1 until h - 1) {
            if (r != 4) tiles[r * w + 8] = InitialCellTile(TileKind.WALL)
        }

        val sim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(9, 1).first, spawnPosY = px(9, 1).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(4, 8).first, spawnPosY = px(4, 8).second),
            ),
        )
        sim.applyItemToSlot(0, redDevilItemType)
        sim.slots[0].stats.bombCapacity = 3
        sim.slots[0].stats.bombPower = 4

        val brain = TacticalBotBrain().also { it.reset() }
        repeat(160) {
            if (sim.slots[1].isTrapped && !sim.board.isCellOnFlame(4, 4, sim.nowMs) && !sim.board.isCellOnFlame(2, 4, sim.nowMs)) return@repeat
            sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
            sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
            sim.step(33L)
        }

        assertTrue(sim.slots[1].isTrapped, "Bot starting far away at (9,1) must navigate to pin-chain setup lane and snipe enemy at (4,8)")
        assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped, "Bot must remain alive and untrapped")
    }

    @Test
    fun `Bot vetoes suicidal close-pin kick and pin-chain setup in 1-wide sealed dead-end without orthogonal pocket`() {
        // 1-wide sealed tunnel (2,1..5): Pin at (2,1), stationary bomb at (2,2) (or Bot with 2 bombs at (2,3)),
        // solid walls on rows 1 & 3 and at (2,5), enemy across barbed wire at (4,3) (unreachable because (3,3) is wall?
        // Put penetrable wire at (3,3) so flame CAN hit enemy at (4,3), tempting a pin-chain, while Bot CANNOT walk through wire (3,3)!).
        val w = 8
        val h = 6
        val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
        tiles[2 * w + 1] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
        tiles[2 * w + 2] = InitialCellTile.EMPTY
        tiles[2 * w + 3] = InitialCellTile.EMPTY
        tiles[2 * w + 4] = InitialCellTile.EMPTY
        // Barbed wire at (3,3) lets flame pass DOWN to enemy at (4,3) if a bomb explodes at (2,3),
        // tempting a suicidal combo, while blocking Bot movement so Bot has ZERO orthogonal escape!
        tiles[3 * w + 3] = penetrableBarbedWire()
        tiles[4 * w + 3] = InitialCellTile.EMPTY

        val sim = BattleSimulation(
            width = w,
            height = h,
            config = SimConfig(enableAutoOutcome = false),
        )
        sim.reset(
            initialTiles = tiles,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 3).first, spawnPosY = px(2, 3).second),
                SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(4, 3).first, spawnPosY = px(4, 3).second),
            ),
        )
        sim.applyItemToSlot(0, kickItemType)
        sim.slots[0].stats.bombCapacity = 3
        sim.slots[0].stats.bombPower = 4

        var kicks = 0
        val sink = object : BattleEventSink {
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
                if (slotId == 0) kicks++
            }
        }

        val brain = TacticalBotBrain().also { it.reset() }
        repeat(45) {
            sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
            sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
            sim.step(33L, sink)
        }

        assertEquals(0, kicks, "Bot sealed in 1-wide corridor with power=4 covering all cells must strictly veto suicidal pin kick")
        assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped, "Bot must not self-trap")
    }

    @Test
    fun `Bot kicks existing bomb into pin, places-and-kicks across barbed wire without Tank, traps cornered enemy, and protects trapped ally`() {
        // 1) Existing bomb kicked into close pin with half-body dodge
        run {
            val w = 9
            val h = 6
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            for (c in 2..7) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[2 * w + 6] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
            tiles[3 * w + 3] = InitialCellTile.EMPTY // Orthogonal safe neighbor of bomb cell (2,3)
            tiles[3 * w + 6] = penetrableBarbedWire()
            tiles[4 * w + 6] = InitialCellTile.EMPTY // Enemy below pin across wire

            val sim = BattleSimulation(width = w, height = h, config = SimConfig(enableAutoOutcome = false))
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 2).first, spawnPosY = px(2, 2).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(4, 6).first, spawnPosY = px(4, 6).second),
                ),
            )
            sim.applyItemToSlot(0, redDevilItemType)
            sim.slots[0].stats.bombPower = 3
            sim.registerBomb(bombId = 8101, ownerSlotId = 1, row = 2, col = 3, power = 3, fuseMs = 2_800L)

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(40) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertTrue(sim.slots[1].isTrapped, "Bot must kick existing bomb (2,3) into pin (2,6) to snipe enemy at (4,6)")
            assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped, "Bot must dodge pin blast unscathed")
        }

        // 2) Camp02-style barbed-wire barrier with NO pins and NO Tank:
        //    Enemy is deep at (2,8) across barbed wire at col 5 (out of reach of any static bomb on cols 1..4 with power=2!).
        //    Walking Bot with KICK must place a bomb, step back, and kick it ACROSS the barbed wire to trap the enemy!
        run {
            val w = 10
            val h = 5
            val tiles = Array(w * h) { idx ->
                val r = idx / w
                val c = idx % w
                when {
                    r == 0 || r == h - 1 || c == 0 || c == w - 1 -> InitialCellTile(TileKind.WALL)
                    c == 5 -> penetrableBarbedWire()
                    c > 5 && r != 2 -> InitialCellTile(TileKind.WALL) // Narrow enemy pocket on row 2 cols 6..8
                    else -> InitialCellTile.EMPTY
                }
            }
            val sim = BattleSimulation(width = w, height = h, config = SimConfig(enableAutoOutcome = false))
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 4).first, spawnPosY = px(2, 4).second),
                    SimSlotSpec(slotId = 1, teamId = 1, isSimulated = true, spawnPosX = px(2, 8).first, spawnPosY = px(2, 8).second),
                ),
            )
            sim.applyItemToSlot(0, kickItemType)
            sim.slots[0].stats.bombPower = 2

            var crossWireKicks = 0
            val sink = object : BattleEventSink {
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
                    if (slotId == 0 && fromCol < 5 && toCol > 5) crossWireKicks++
                }
            }

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(120) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L, sink)
            }
            assertTrue(crossWireKicks >= 1, "Walking Bot with KICK must place and kick bomb across barbed wire col 5")
            assertTrue(sim.slots[1].isTrapped, "Cross-wire kicked bomb must trap enemy deep at (2,8)")
            assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped)
        }

        // 3) Teammate protection veto: kicking bomb (2,3) RIGHT into pin (2,5) would hit trapped ally at (1,5) AND enemy at (3,5) -> MUST VETO!
        run {
            val w = 8
            val h = 5
            val tiles = Array(w * h) { InitialCellTile(TileKind.WALL) }
            for (c in 1..6) tiles[2 * w + c] = InitialCellTile.EMPTY
            tiles[2 * w + 5] = InitialCellTile(TileKind.EMPTY, isPinTile = true)
            tiles[1 * w + 3] = InitialCellTile.EMPTY
            tiles[1 * w + 5] = penetrableBarbedWire() // Blocks rescue walk, lets flame hit ally? Put ally behind wire at (0,5)!
            tiles[0 * w + 5] = InitialCellTile.EMPTY
            tiles[3 * w + 5] = penetrableBarbedWire()
            tiles[4 * w + 5] = InitialCellTile.EMPTY

            val sim = BattleSimulation(width = w, height = h, config = SimConfig(enableAutoOutcome = false))
            sim.reset(
                initialTiles = tiles,
                slotSpecs = listOf(
                    SimSlotSpec(slotId = 0, teamId = 0, spawnPosX = px(2, 2).first, spawnPosY = px(2, 2).second),
                    SimSlotSpec(slotId = 1, teamId = 0, isSimulated = true, spawnPosX = px(0, 5).first, spawnPosY = px(0, 5).second),
                    SimSlotSpec(slotId = 2, teamId = 1, isSimulated = true, spawnPosX = px(4, 5).first, spawnPosY = px(4, 5).second),
                ),
            )
            sim.applyItemToSlot(0, kickItemType)
            sim.slots[0].stats.bombPower = 3
            // Ally slot 1 is trapped in isolated 1x1 cell (0,5) within power=3 of pin (2,5)
            sim.trapActor(1)
            val bomb = sim.registerBomb(bombId = 8201, ownerSlotId = 2, row = 2, col = 3, power = 3, fuseMs = 2_800L)!!

            val brain = TacticalBotBrain().also { it.reset() }
            repeat(25) {
                sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
                sim.setIntent(2, BotMoveDirection.NONE, placeBomb = false)
                sim.step(33L)
            }
            assertEquals(3, bomb.gridCol, "Bot must veto kicking bomb into pin when explosion would hit trapped teammate")
        }
    }

    @Test
    fun `Default TacticalBotBrain with active bomb kick enabled performs zero wasted kicks during pure box farming`() {
        // Place passive enemy in sealed far corner on Village10 so slot 0 purely farms boxes & items with KICK + RED_DEVIL:
        // even with enableActiveBombKick = true (default), slot 0 must NOT wastefully kick its own farming bombs!
        val spec = HeadlessMatchSpec.forMapName(
            mapName = "Village10",
            slots = listOf(
                HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { TacticalBotBrain() }),
                HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { TacticalBotBrain() }),
            ),
            seed = 77,
            config = SimConfig(gameOverDelayMs = 0L),
            maxTicks = 300,
        )
        val sim = BattleSimulation.fromMapTemplate(
            template = spec.template!!,
            mapId = spec.mapId,
            slotSpecs = listOf(
                SimSlotSpec(slotId = 0, teamId = 0),
                SimSlotSpec(slotId = 1, teamId = 1),
            ),
            randomSeed = 77,
            config = spec.config,
        )
        sim.applyItemToSlot(0, kickItemType)
        sim.applyItemToSlot(0, redDevilItemType)
        val brain = TacticalBotBrain().also { it.reset() }
        var kicks = 0
        val sink = object : BattleEventSink {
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
                if (slotId == 0) kicks++
            }
        }
        repeat(300) {
            if (sim.isFinished) return@repeat
            sim.setIntent(0, brain.decideBattle(sim.observationView(0)))
            sim.setIntent(1, BotMoveDirection.NONE, placeBomb = false)
            sim.step(33L, sink)
        }
        assertTrue(sim.slots[0].isAlive && !sim.slots[0].isTrapped)
        assertEquals(0, kicks, "Active kick enabled Bot must perform 0 wasted kicks during pure box farming away from enemy")
    }

    @Test
    fun `Active bomb kick improves walking combat on Camp pin and barrier arenas over kick-disabled baseline`() {
        val maps = listOf("Camp01", "Camp02", "Camp04", "Camp08")
        val specs = mutableListOf<HeadlessMatchSpec>()
        for (mapName in maps) {
            for (seed in 1..3) {
                specs += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { TacticalBotBrain(TacticalParams(enableActiveBombKick = true)) }),
                        HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                    ),
                    seed = seed * 307,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
                specs += HeadlessMatchSpec.forMapName(
                    mapName = mapName,
                    slots = listOf(
                        HeadlessSlotConfig(slotId = 0, teamId = 0, brainFactory = { bnbemu.server.bot.legacy.TacticalBotBrain() }),
                        HeadlessSlotConfig(slotId = 1, teamId = 1, brainFactory = { TacticalBotBrain(TacticalParams(enableActiveBombKick = true)) }),
                    ),
                    seed = seed * 307,
                    config = SimConfig(matchTimeoutMs = 75_000L, gameOverDelayMs = 0L),
                    maxTicks = 2_000,
                )
            }
        }

        val summary = HeadlessMatchRunner.runBatch(specs)
        var activeWins = 0
        var legacyWins = 0
        summary.results.forEachIndexed { idx, res ->
            val newTeam = if (idx % 2 == 0) 0 else 1
            val legTeam = 1 - newTeam
            when (val out = res.outcome) {
                is SimMatchOutcome.TeamWin -> {
                    if (out.teamId == newTeam) activeWins++
                    else if (out.teamId == legTeam) legacyWins++
                }
                SimMatchOutcome.Draw -> Unit
            }
        }
        println("[Active Bomb Kick 1v1 A/B] Camp01/02/04/08 activeWins=$activeWins, legacyWins=$legacyWins, draws=${summary.draws}")
        assertTrue(
            activeWins > legacyWins,
            "TacticalBotBrain with active bomb kick enabled must outperform legacy on Camp maps ($activeWins vs $legacyWins, draws=${summary.draws})",
        )
    }
}
