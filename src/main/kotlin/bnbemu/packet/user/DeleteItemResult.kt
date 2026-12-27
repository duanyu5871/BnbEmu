package bnbemu.packet.user

import bnbemu.netty.PKT

/**
 * S→C op 206: 删除背包物品结果 (DeleteItemResult)
 *
 * 逆向确认 (CA.exe EN v18):
 * - 分发路径: `CMyPageDialog::OnPacket` (`sub_5E4AAC` @0x005E4AAC, `dword_99B80C`):
 *   `v4 = opcode - 206; if (v4 == 0) sub_5E032D(this, a2);`
 * - `sub_5E032D` (`0x005E032D`) 读包顺序:
 *   - `E1(result)`:
 *     - `0` ([DELETE_ITEM_ERROR]): 弹 `"ErrorWhileDeletingItems"`
 *     - `1` ([DELETE_ITEM_SSN_MISMATCH]): 弹 `"SSNMismatched"`
 *     - `2` ([DELETE_ITEM_SUCCESS]): 续读 `E4(itemId) + E4(bagIndex)`，
 *       调 `sub_65B8B6(CUserInventory*, itemId)` 从背包向量/装备槽移除该物品，
 *       若个人中心展示槽引用了该物品 (`sub_672804`) 则同步刷新 (`sub_5DA191`)
 *     - `3` ([DELETE_ITEM_NEXON_PASS_MISMATCH]): 弹 `"NexonPassMismatched"`
 *     - `4` ([DELETE_ITEM_LOCK_WRONG_PASSWORD]): 弹 `"ItemLockErrWrongPassword"`
 */
const val DELETE_ITEM_ERROR = 0
const val DELETE_ITEM_SSN_MISMATCH = 1
const val DELETE_ITEM_SUCCESS = 2
const val DELETE_ITEM_NEXON_PASS_MISMATCH = 3
const val DELETE_ITEM_LOCK_WRONG_PASSWORD = 4

fun DeleteItemResult(
    result: Int = DELETE_ITEM_SUCCESS,
    itemId: Int = 0,
    bagIndex: Int = 0,
) = PKT {
    Encode1(result)
    if (result == DELETE_ITEM_SUCCESS) {
        Encode4(itemId)
        Encode4(bagIndex)
    }
}
