package bnbemu.domain

import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test
import kotlin.random.Random

class CharacterRulesTest {

    @Test
    fun `CharacterType covers playable and hidden bomber ids excluding AI NPCs`() {
        val expected = ((0..15) + (17..19) + (25..28) + (30..31)).toSet()
        assertEquals(expected, CharacterType.entries.map { it.value }.toSet())
        assertEquals(30, CharacterType.Erini.value)
        assertEquals(31, CharacterType.SuperErini.value)
    }

    @Test
    fun `bomberModelName maps 8 to 31 excluding AI NPCs`() {
        assertEquals("Dao", CharacterRules.bomberModelName(0))
        assertEquals("Marid", CharacterRules.bomberModelName(4))
        assertEquals("Marid", CharacterRules.bomberModelName(10))
        assertEquals("Sue", CharacterRules.bomberModelName(8))
        assertEquals("HooU", CharacterRules.bomberModelName(9))
        assertEquals("LuxuryKephi", CharacterRules.bomberModelName(11))
        assertEquals("SuperUni", CharacterRules.bomberModelName(12))
        assertEquals("SuperUni", CharacterRules.bomberModelName(13))
        assertEquals("SuperDao", CharacterRules.bomberModelName(14))
        assertEquals("SuperSue", CharacterRules.bomberModelName(15))
        assertEquals("Dao", CharacterRules.bomberModelName(16))
        assertEquals("SuperMoss", CharacterRules.bomberModelName(17))
        assertEquals("SuperDiz", CharacterRules.bomberModelName(18))
        assertEquals("Ray", CharacterRules.bomberModelName(19))
        assertEquals("SuperHooU", CharacterRules.bomberModelName(25))
        assertEquals("Lucy", CharacterRules.bomberModelName(26))
        assertEquals("SuperRay", CharacterRules.bomberModelName(27))
        assertEquals("SuperLucy", CharacterRules.bomberModelName(28))
        assertEquals("Dao", CharacterRules.bomberModelName(29))
        assertEquals("Erini", CharacterRules.bomberModelName(30))
        assertEquals("SuperErini", CharacterRules.bomberModelName(31))

        // AI 专用 NPC (20..24) 及未知 ID 回退至 Dao
        for (npcId in 20..24) {
            assertEquals("Dao", CharacterRules.bomberModelName(npcId))
        }
        assertEquals("Dao", CharacterRules.bomberModelName(99))
    }

    @Test
    fun `rollRandomBomber draws from base characters when profile is absent or unequipped`() {
        val rng = Random(2026)
        val counts = mutableMapOf<Int, Int>()
        repeat(8_000) {
            val id = CharacterRules.rollRandomBomber(rng = rng)
            counts[id] = (counts[id] ?: 0) + 1
        }
        assertEquals((0 until CharacterRules.NORMAL_BOMBER_COUNT).toSet(), counts.keys)

        // 仅在背包持有、未装备升级卡时，不应变成升级角色
        val unequipped = PlayerProfile(
            userId = 1,
            username = "test",
            inventory = listOf(
                UserItemEntry(
                    itemId = CharacterRules.MARID_EVO_CARD_ITEM_ID,
                    equipSlot = null,
                ),
            ),
        )
        val rolledSet = (1..200).map { CharacterRules.rollRandomBomber(profile = unequipped, rng = rng) }.toSet()
        assertEquals((0 until CharacterRules.NORMAL_BOMBER_COUNT).toSet(), rolledSet)
    }

    @Test
    fun `rollRandomBomber upgrades rolled base characters when evo card is equipped`() {
        val maridRule = CharacterRules.EVO_CARDS.first { it.baseCharId == CharacterType.Marid.value }
        val daoRule = CharacterRules.EVO_CARDS.first { it.baseCharId == CharacterType.Dao.value }
        val profile = PlayerProfile(
            userId = 2,
            username = "evo",
            inventory = listOf(
                UserItemEntry(itemId = maridRule.itemId, equipSlot = maridRule.compositeSlot),
                UserItemEntry(itemId = daoRule.itemId, equipSlot = daoRule.compositeSlot),
            ),
        )

        val rng = Random(2026)
        val rolledSet = (1..400).map { CharacterRules.rollRandomBomber(profile = profile, rng = rng) }.toSet()
        val expected = ((0 until CharacterRules.NORMAL_BOMBER_COUNT).toSet()
            - setOf(CharacterType.Marid.value, CharacterType.Dao.value)
            + setOf(CharacterType.PoshEvie.value, CharacterType.SuperDao.value))
        assertEquals(expected, rolledSet)
    }
}
