package bnbemu.handler.user

import bnbemu.data.ItemDefCatalog
import bnbemu.netty.Decode4
import bnbemu.netty.PKTHandler
import bnbemu.packet.ClientStage
import bnbemu.packet.SquareChangeEquip
import bnbemu.packet.room.SetPlayer
import bnbemu.packet.user.DELETE_ITEM_ERROR
import bnbemu.packet.user.DELETE_ITEM_SUCCESS
import bnbemu.packet.user.DeleteItemResult
import bnbemu.server.Channel
import bnbemu.server.Room
import bnbemu.service.PlayerService
import bnbemu.service.player
import org.tinylog.kotlin.Logger

/**
 * C→S op 269: 删除背包物品请求 (DeleteItemReq)
 *
 * 逆向确认 (CA.exe EN v18):
 * - 发包点: `sub_6543AC` (`0x006543AC`, 由 `sub_654FD9` 背包右键菜单 case 4 触发，
 *   确认 `"SureToDelete"` 后构造 `CSendPacket_CtorWithOp(v26, 269)`)：
 *   - `E4(itemId)`   ← `sub_651509(this[2], a2)`
 *   - 可选 `EStr(ssn)`（仅 feature 57 开启时，EN 关闭）
 *   - 可选 `EStr(lockPwd)`（仅 feature 65 开启时，EN 关闭）
 *   - `E4(bagIndex)` ← `a2`（背包视图索引）
 * - 实测抓包样本 (删除 2082): `96 CA 5B B7 96 CA 53 95` = `E4(2082) + E4(0)` (8B)。
 * - 应答包: S→C **op 206** (`DeleteItemResult`, `CMyPageDialog::sub_5E032D`):
 *   - 成功: `E1(2) + E4(itemId) + E4(bagIndex)`
 *   - 失败: `E1(0)`（弹 `"ErrorWhileDeletingItems"`）
 */
val DeleteItemReq = PKTHandler { c ->
    if (readableBytes() < 4) {
        Logger.warn("[DeleteItemReq] 包体过短 (${readableBytes()}B), 忽略")
        return@PKTHandler
    }

    val itemId = Decode4
    val bagIndex = if (readableBytes() >= 4) Decode4 else 0

    val player = c.player
    if (player == null) {
        Logger.warn("[DeleteItemReq] 未绑定玩家档案，拒绝删除 itemId=$itemId bagIndex=$bagIndex")
        c send DeleteItemResult(result = DELETE_ITEM_ERROR)
        return@PKTHandler
    }

    val outcome = PlayerService.deleteItem(player.userId, itemId)
    if (!outcome.removed) {
        Logger.warn("[DeleteItemReq] 玩家 ${player.charName} 背包中不存在 itemId=$itemId (bagIndex=$bagIndex)")
        c send DeleteItemResult(result = DELETE_ITEM_ERROR)
        return@PKTHandler
    }

    val itemName = ItemDefCatalog.find(itemId)?.name ?: "未知物品"
    Logger.info(
        "[DeleteItemReq] 玩家 ${player.charName} 删除物品成功: itemId=$itemId ($itemName) " +
            "bagIndex=$bagIndex wasEquipped=${outcome.wasEquipped}, 剩余库存=${player.inventory.map { it.itemId }}"
    )

    c send DeleteItemResult(
        result = DELETE_ITEM_SUCCESS,
        itemId = itemId,
        bagIndex = bagIndex,
    )

    if (outcome.wasEquipped) {
        val room = Room.current
        val roomSlotIdx = room?.slots?.indexOfFirst {
            it.humanClient === c || it.humanUserId == player.userId
        } ?: -1
        if (room != null && roomSlotIdx != -1) {
            room.BC(SetPlayer(roomSlotIdx, room.slots[roomSlotIdx], player, withEnterEffect = false))
        }
        if (c.stage == ClientStage.Square.value) {
            val sqPlayer = Channel.current.square.findByClient(c)
                ?: Channel.current.square.findByUserId(player.userId)
            if (sqPlayer != null) {
                Channel.current.square.broadcast(SquareChangeEquip(sqPlayer.slot, player))
            }
        }
    }
}
