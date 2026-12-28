package bnbemu.domain

import kotlin.random.Random

/**
 * 角色映射与进阶规则（单一事实源）。
 *
 * 统一收口原分散在 CreateSessionReq / Room / SelectBomberReq / UserInfoReq
 * 与 packet/user/UserInventory.kt 的角色规则。
 */
object CharacterRules {
    /** 角色升级卡（category=16）规则：基础角色 → 进阶角色 */
    data class EvoCardRule(
        val itemId: Int,
        val baseCharId: Int,
        val evolvedCharId: Int,
    ) {
        /** 客户端 `sub_67884E(16) == 6`，复合槽位 = 24×6 + baseCharId */
        val compositeSlot: Int get() = 6 * EQUIP_SLOTS_PER_GROUP + baseCharId
    }

    /** 蓝妹妹 (Posh Evie / LuxuryMarid) 进阶角色卡独立 itemId（1600 + skinId，不再占用 2082 蝴蝶翅膀） */
    const val MARID_EVO_CARD_ITEM_ID = 1610

    /** 蓝妹妹进阶卡的复合槽位 0x94 (148) = 24×6 + 4（客户端 `sub_67884E(16) == 6`） */
    const val MARID_EVO_CARD_COMPOSITE_SLOT = 6 * EQUIP_SLOTS_PER_GROUP + EquipSlot.CHAR_DECO

    /** 全部 6 张角色升级卡映射（基础角色 → 进阶角色，itemId = 1600 + skinId） */
    val EVO_CARDS: List<EvoCardRule> = listOf(
        EvoCardRule(itemId = MARID_EVO_CARD_ITEM_ID, baseCharId = CharacterType.Marid.value, evolvedCharId = CharacterType.PoshEvie.value),
        EvoCardRule(itemId = 1611, baseCharId = CharacterType.Plunk.value, evolvedCharId = CharacterType.LuxuryKephi.value),
        EvoCardRule(itemId = 1612, baseCharId = CharacterType.Ike.value, evolvedCharId = CharacterType.SuperUni.value),
        EvoCardRule(itemId = 1614, baseCharId = CharacterType.Dao.value, evolvedCharId = CharacterType.SuperDao.value),
        EvoCardRule(itemId = 1617, baseCharId = CharacterType.Moss.value, evolvedCharId = CharacterType.SuperMoss.value),
        EvoCardRule(itemId = 1618, baseCharId = CharacterType.Diz.value, evolvedCharId = CharacterType.SuperDiz.value),
    )

    private val evoCardByBaseChar: Map<Int, EvoCardRule> = EVO_CARDS.associateBy { it.baseCharId }

    /** 基础普通角色数（0..7：Dao..Plunk，对应 BomberAttr 类别 0） */
    const val NORMAL_BOMBER_COUNT = 8

    /**
     * 解析选角实际生效的角色 ID：
     * 客户端在选角界面点击进阶角色时会上报对应的基础角色 ID，
     * 当玩家持有并装备对应进阶卡（或未传入档案的规则查询）时映射为进阶形态。
     */
    fun resolveEffectiveBomber(requestedBomber: Int, profile: PlayerProfile? = null): Int {
        val rule = evoCardByBaseChar[requestedBomber] ?: return requestedBomber
        return if (profile == null || profile.hasEquippedItem(rule.itemId)) {
            rule.evolvedCharId
        } else {
            requestedBomber
        }
    }

    /**
     * 随机选角（问号哨兵 [bnbemu.packet.battle.RANDOM_CHARACTER_ID] = 13）掷骰：
     * 从 0..7 基础角色中均匀抽取；若传入玩家档案且已装备对应进阶角色卡，则映射为升级角色。
     */
    fun rollRandomBomber(profile: PlayerProfile? = null, rng: Random = Random.Default): Int {
        val rolled = rng.nextInt(NORMAL_BOMBER_COUNT)
        return if (profile != null) resolveEffectiveBomber(rolled, profile) else rolled
    }

    private val characterTypeById: Map<Int, CharacterType> =
        CharacterType.entries.associateBy { it.value }

    /**
     * 角色 (bomber id) → 模型名（供 op 60 cat=3 表情/动作定义同步用）。
     * 默认取 [CharacterType.name]，仅对复用基础形态模型名的角色做特判。
     */
    fun bomberModelName(bomber: Int): String = when (bomber) {
        CharacterType.PoshEvie.value -> CharacterType.Marid.name
        CharacterType.SuperUni1.value -> CharacterType.SuperUni.name
        else -> characterTypeById[bomber]?.name ?: CharacterType.Dao.name
    }
}
