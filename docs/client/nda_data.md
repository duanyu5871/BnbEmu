`ndadata` 机制本质上是客户端的 **WDA（Web Download Agent）按需资源动态下载与热挂载系统**，核心由单例类 `CWDAAgent`（`dword_993D5C`）和基于 WinINet 的异步下载模块 `CHttpDownModule`（`sub_6D0954` / `sub_6D0E27`）共同实现。

### 一、核心前提（总开关）

所有下载请求最终都会汇入 `CWDAAgent::RequestDownload`（`sub_6D29C1`），其入口第一道检查是：
```c
if ( !sub_42781C((_DWORD *)(this + 64)) ) // 检查 WDA 基地址字符串是否非空
```
- **WDA 基地址（`this + 64`）来源于服务端握手包**：客户端连接服务器并在 `sub_68F94A` -> `sub_6CE845` -> `sub_6CE38B` 解析响应包时，如果服务端返回的标志字节 `sub_78F370(a2) == 1`，客户端会读取随后下发的 URL 字符串，调用 `sub_6D2B9F` 写入 `this + 64`（当区域判断 `sub_6C05A7(4)` 为假时，还会自动拼接 `/%03d/` 地区编号，编号由 `sub_6D1509` 返回）。
- 如果服务端未下发该 URL（或标志位不为 `1`），`this + 64` 始终为空，**客户端不会触发任何 `ndadata` HTTP 下载**。

---

### 二、触发下载的两种场景与精确条件

#### 1. 握手阶段：强制下载清单文件 `wda.lst`
在 `sub_6D2B9F` 设置好 WDA 基地址后，客户端会**无条件立即触发一次下载**：
1. 先调用 `DeleteFileA("ndadata\\wda.lst")`（`dword_A353C4`）删除本地旧清单；
2. 紧接着调用 `sub_6D29C1(this, "wda.lst", 0)`，向 `<BaseURL>wda.lst` 发起异步 HTTP 下载（`sub_6D0C90` 中对 `.lst` 后缀特殊处理，失败最多重试 **10 次**，普通 `.pak` 为 **2 次**）。
3. **作用（缓存失效校验）**：`wda.lst` 下载完毕后，回调 `sub_6D2576` -> `sub_6D1A42()` 解析清单，逐项比对 `ndadata\` 下本地文件的**存在性、修改时间（`ftLastWriteTime`）和文件大小（`nFileSizeHigh`/`nFileSizeLow`）**。只要任一项不匹配，就会从 VFS 中卸载该资源并**删除本地同名的 `.*`（`.pak`/`.idx`/`.idd`）**，从而迫使后续用到时重新下载。

#### 2. 运行期按需加载：VFS 查不到资源时触发 `.pak` 下载
游戏运行中加载各类资源时，会先调用 `sub_767920(dword_A43988, path)` 查询已挂载的虚拟文件系统（`.idx`/`.idd`）。**当返回 `0`（资源不在本地已挂载包中）**，且允许 WDA 加载时，会调用 `sub_6D2C42(dword_993D5C, name, 0)`（自动剥离 `ndadata\` 前缀并追加 `.pak` 后缀），再进入 `sub_6D29C1`。

在 `sub_6D29C1(this, fileName, a3)` 内部，**同时满足以下条件才会真正发起 HTTP 网络下载**（`sub_6D0E27` -> `CreateThread(sub_6D0C90)` -> `InternetOpenUrlA`）：
1. **WDA 基地址非空**（`this + 64` 非空）；
2. 若未强制重下（`a3 == 0`，目前全部调用点均传 `0`）：
    - **本次进程尚未请求过该文件**：在 `CWDAAgent` 的状态表（`this + 16`，`std::map<string, int>`）中查无记录（`sub_6D18DE` 返回 end）。状态值：`0` = 下载中，`1` = 成功，`2` = 解压失败；
    - **本地 `ndadata\<name>.pak` 不存在或大小为 0**（`sub_6D1587` 返回 `0`）。
      > **注意**：如果本地 `ndadata\<name>.pak` 已存在且非空，则**不会走网络下载**，而是直接同步调用 `sub_6D2576` 进行解压与热挂载。

---

### 三、具体会触发 `.pak` 按需下载的资源类型

代码中共有 16 处 `sub_6D2C42` 调用点，覆盖的资源包括：

| 资源类别 | 关键函数 | 请求的 `.pak` 命名/路径特征 |
| :--- | :--- | :--- |
| 角色服装/部件 | `sub_458AEB` (`sub_457E85`) | `A%02d_%1d0_%04d.pak` / `A%02d_%1d1_%04d.pak` |
| 角色装饰 | `sub_46AFDA` (`sub_46AC5B`)、`sub_46C2A3` | `CharDeco_%c%04d.pak` / `C%02d_CharDeco_%c%04d.pak` 等 |
| 泡泡/水球 | `sub_45AA0F` (`sub_45A8EC`) | `Bomb%03d.pak` |
| 胜利动画特效 | `sub_46CAAA` (`sub_46C7BD`) | `Fanfare%03d.pak` |
| 槽位/道具外观 | `sub_476567` (`sub_47628E`) | `Slot%02d_%04d.pak` |
| 道具/UI 图标 | `sub_6503A3`、`sub_6504A5`、`sub_67C37F` | `Icon/...` 去掉斜杠后对应 `.pak` |
| 等级/段位/ID 装饰 | `sub_6933A2`、`sub_69392D`、`sub_6940B9` | `GradeDeco/`、`LadderDeco/`、`IDDeco_C%03d.pak` |
| 动态图片/活动图 | `CWDAImg`（`sub_6D2EF0`）、`sub_4D81F8`、`sub_5EC546`、`sub_699D5E` | 按资源路径截取文件名（其中 `sub_4D81F8` 限制单实例最多触发 6 次，`(this+18) <= 5`） |

---

### 四、下载完成后的处理与清理闭环

1. **校验与解压**：下载线程 `sub_6D0C90` 完成后触发回调 `sub_6D2B4E` -> `sub_6D2576`。若同名 `.idx` 或 `.idd` 不存在，则调用 `sub_6D118E` 校验 `PACK0001` 魔数并解压生成 `.idx` / `.idd`，同时将耗时写入 `ndadata\WDA report.txt`。
2. **热挂载**：调用 `sub_7686C0(dword_A43988, ...)` 将新包挂载到 VFS；若包内包含 `ObjectTable/<name>`，还会调用 `sub_47E409` 注册对象表。随后将状态表置为 `1`。
3. **异常清理**：进程退出析构 `CWDAAgent`（`sub_6D2136`）时，会遍历状态表，将所有状态 `!= 1`（下载未完成或解压失败）的本地文件直接 `DeleteFileA` 删除，防止残留损坏文件。