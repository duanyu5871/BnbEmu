package bnbemu.netty

import bnbemu.domain.PlayerProfile
import bnbemu.domain.UserItemEntry
import bnbemu.handler.user.DeleteItemReq
import bnbemu.packet.user.DELETE_ITEM_ERROR
import bnbemu.packet.user.DELETE_ITEM_SUCCESS
import bnbemu.packet.user.DeleteItemResult
import bnbemu.service.PlayerService
import io.netty.buffer.Unpooled
import io.netty.channel.embedded.EmbeddedChannel
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

/**
 * C→S op 269 (DeleteItemReq) 与 S→C op 206 (DeleteItemResult) 回归测试。
 */
class DeleteItemTest {

    private val baseUserId = 9250

    private fun hexToBytes(hex: String): ByteArray =
        hex.replace(" ", "").chunked(2).map { it.toInt(16).toByte() }.toByteArray()

    @Test
    fun testOpcodeBindings() {
        assertEquals("DeleteItemReq", OpcodeManager.recvOps[269])
        assertNotNull(handlerArray[269], "Handler 269 (DeleteItemReq) must be registered")

        val pkt = DeleteItemResult(result = DELETE_ITEM_SUCCESS, itemId = 2082, bagIndex = 0)
        assertEquals(206, OpcodeManager.getSendOp(pkt::class.java), "DeleteItemResult send opcode must be 206")
    }

    @Test
    fun testDeleteCapturedItem2082FromBag() {
        val ch = EmbeddedChannel()
        val cs = ClientSocket()
        val user = PlayerService.registerProfile(
            PlayerProfile(
                userId = baseUserId,
                username = "del_tester_1",
                charName = "del_tester_1",
                inventory = listOf(
                    UserItemEntry(itemId = 2082, count = 1, equipSlot = null),
                    UserItemEntry(itemId = 710418, count = 1, equipSlot = null),
                ),
            )
        )
        cs.playerId = user.userId
        ch.pipeline().addLast(cs)

        try {
            // 真实抓包样本: 删除背包内装备 2082 (bagIndex=0)
            val buf = Unpooled.wrappedBuffer(hexToBytes("96 CA 5B B7 96 CA 53 95"))
            with(DeleteItemReq) { buf.handle(cs) }
            assertEquals(0, buf.readableBytes(), "op 269 请求体必须完整消费")

            // 服务端库存已删除 2082，其他物品保留
            assertFalse(user.hasItem(2082), "2082 必须从玩家库存移除")
            assertTrue(user.hasItem(710418), "未删除的其他物品必须保留")

            // 应答包: S→C op 206, E1(2) + E4(2082) + E4(0)
            val reply = ch.readOutbound<PKT>()
            assertNotNull(reply, "删除成功必须回复 DeleteItemResult (op 206)")
            assertEquals(206, OpcodeManager.getSendOp(reply!!::class.java))

            val out = Unpooled.buffer()
            reply.encode(SendPacketBase(out))
            assertEquals(DELETE_ITEM_SUCCESS, out.Decode1)
            assertEquals(2082, out.Decode4)
            assertEquals(0, out.Decode4)
            assertEquals(0, out.readableBytes(), "成功应答体应为 9 字节")
        } finally {
            ch.finishAndReleaseAll()
        }
    }

    @Test
    fun testDeleteMissingItemReturnsError() {
        val ch = EmbeddedChannel()
        val cs = ClientSocket()
        val user = PlayerService.registerProfile(
            PlayerProfile(
                userId = baseUserId + 1,
                username = "del_tester_2",
                charName = "del_tester_2",
            )
        )
        cs.playerId = user.userId
        ch.pipeline().addLast(cs)

        try {
            val buf = Unpooled.wrappedBuffer(hexToBytes("96 CA 5B B7 96 CA 53 95"))
            with(DeleteItemReq) { buf.handle(cs) }

            val reply = ch.readOutbound<PKT>()
            assertNotNull(reply, "删除不存在物品时应回复错误包 op 206")
            assertEquals(206, OpcodeManager.getSendOp(reply!!::class.java))

            val out = Unpooled.buffer()
            reply.encode(SendPacketBase(out))
            assertEquals(DELETE_ITEM_ERROR, out.Decode1)
            assertEquals(0, out.readableBytes(), "错误应答体应仅含 1 字节错误码")
        } finally {
            ch.finishAndReleaseAll()
        }
    }
}
