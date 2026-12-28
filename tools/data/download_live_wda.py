#!/usr/bin/env python3
"""
Batch downloader for BnB WDA (ndadata) resources listed in wda.lst / wda.lst.txt.

Features:
- Supports reading binary reference/wda.lst directly or decoded TSV reference/wda.lst.txt
- Downloads into a dedicated subdirectory (default: reference/wda_downloads)
- Skips files that already exist in the output directory (resume-friendly)
- Atomic writes via .part temp files
- Preserves original mtime from wda.lst so CA.exe's wda.lst check (sub_6D1A42) matches
- Multi-threaded with retries, live progress, and failed.txt logging
- Pure Python stdlib (no third-party packages required)
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime
import os
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import zlib
from dataclasses import dataclass
from pathlib import Path

DEFAULT_BASE_URL = "http://bnb.dorado.sdo.com/bnb/WDA_LIVE/WDA/"
DEFAULT_INPUT = "reference/wda.lst"
DEFAULT_OUTPUT = "reference/wda_downloads"
FILETIME_EPOCH_DIFF_100NS = 116444736000000000

# 按文件名前缀跳过下载（不区分大小写，直接在此列表中增删即可；留空表示不过滤）
# 示例: SKIP_PREFIXES = ["CBNB_", "EventPopup", "HCM_"]
SKIP_PREFIXES: list[str] = ['CBNB_shopup', 'CBNB_notice', 'EventPopup_CABoard', 'HCM_', 'eventpopup_']


@dataclass(frozen=True)
class WdaEntry:
    name: str
    size: int
    mtime_unix: float | None


def parse_wda_lst(path: Path) -> list[WdaEntry]:
    data = path.read_bytes()
    if len(data) < 18 or data[:4] != b"ssi1":
        raise ValueError(f"{path} 不是有效的 ssi1 格式 wda.lst")

    stored_sum, = struct.unpack_from("<I", data, 4)
    calc_sum = zlib.adler32(data[8:], 0) & 0xFFFFFFFF
    if stored_sum != calc_sum:
        raise ValueError(
            f"校验和不匹配: stored=0x{stored_sum:08x}, calc=0x{calc_sum:08x}"
        )

    raw = zlib.decompress(data[18:])
    pos = 0
    count, = struct.unpack_from("<I", raw, pos)
    pos += 4

    entries: list[WdaEntry] = []
    for _ in range(count):
        slen, = struct.unpack_from("<I", raw, pos)
        pos += 4
        name = raw[pos : pos + slen].decode("ascii", errors="strict")
        pos += slen
        ft_low, ft_high, size_high, size_low = struct.unpack_from("<IIII", raw, pos)
        pos += 16

        ft = (ft_high << 32) | ft_low
        fsize = (size_high << 32) | size_low
        mtime_unix = (
            (ft - FILETIME_EPOCH_DIFF_100NS) / 10_000_000.0
            if ft > FILETIME_EPOCH_DIFF_100NS
            else None
        )
        entries.append(WdaEntry(name=name, size=fsize, mtime_unix=mtime_unix))

    return entries


def parse_wda_txt(path: Path) -> list[WdaEntry]:
    entries: list[WdaEntry] = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or line.startswith("filename\t"):
                continue
            parts = line.split("\t")
            name = parts[0]
            size = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else -1
            mtime_unix: float | None = None
            if len(parts) > 2:
                try:
                    dt = datetime.datetime.strptime(
                        parts[2], "%Y-%m-%d %H:%M:%S UTC"
                    ).replace(tzinfo=datetime.timezone.utc)
                    mtime_unix = dt.timestamp()
                except ValueError:
                    mtime_unix = None
            entries.append(WdaEntry(name=name, size=size, mtime_unix=mtime_unix))
    return entries


def load_entries(path: Path) -> list[WdaEntry]:
    if path.suffix.lower() == ".txt":
        return parse_wda_txt(path)
    return parse_wda_lst(path)


def format_bytes(n: float) -> str:
    for unit in ("B", "KiB", "MiB", "GiB"):
        if n < 1024.0 or unit == "GiB":
            return f"{n:.2f} {unit}"
        n /= 1024.0
    return f"{n:.2f} GiB"


def unpack_pak(
    pak_path: Path,
    unpack_dir: Path,
) -> tuple[str, str, str | None]:
    """
    Unpack a PACK0001 .pak file into <stem>.idx and <stem>.idd inside unpack_dir.
    Returns: (status, pak_name, error_msg) where status in {"skipped", "ok", "failed"}.
    """
    stem = pak_path.stem
    idx_dest = unpack_dir / f"{stem}.idx"
    idd_dest = unpack_dir / f"{stem}.idd"
    if idx_dest.exists() and idd_dest.exists():
        return ("skipped", pak_path.name, None)

    idx_tmp = unpack_dir / f"{stem}.idx.part"
    idd_tmp = unpack_dir / f"{stem}.idd.part"
    try:
        data = pak_path.read_bytes()
        if len(data) < 24 or data[:8] != b"PACK0001":
            return ("failed", pak_path.name, "invalid magic (expected PACK0001)")

        pos = 8
        outputs: list[bytes] = []
        for label in ("idx", "idd"):
            if pos + 8 > len(data):
                return ("failed", pak_path.name, f"truncated header for .{label}")
            comp_size, uncomp_size = struct.unpack_from("<II", data, pos)
            pos += 8
            if pos + comp_size > len(data):
                return ("failed", pak_path.name, f"truncated payload for .{label}")
            raw = zlib.decompress(data[pos : pos + comp_size])
            pos += comp_size
            if len(raw) != uncomp_size:
                return (
                    "failed",
                    pak_path.name,
                    f".{label} size mismatch: got {len(raw)}, expected {uncomp_size}",
                )
            outputs.append(raw)

        idx_tmp.write_bytes(outputs[0])
        idd_tmp.write_bytes(outputs[1])
        os.replace(idx_tmp, idx_dest)
        os.replace(idd_tmp, idd_dest)
        return ("ok", pak_path.name, None)
    except Exception as e:
        idx_tmp.unlink(missing_ok=True)
        idd_tmp.unlink(missing_ok=True)
        return ("failed", pak_path.name, str(e))


def run_unpack_batch(
    pak_files: list[Path],
    unpack_dir: Path,
    workers: int,
) -> int:
    unpack_dir.mkdir(parents=True, exist_ok=True)
    total = len(pak_files)
    print(f"开始解包: {total} 个 .pak 文件 -> {unpack_dir.resolve()} | 并发: {workers}")
    if total == 0:
        return 0

    ok_cnt = 0
    skip_cnt = 0
    fail_cnt = 0
    done_cnt = 0
    failed_items: list[tuple[str, str]] = []
    start_ts = time.monotonic()
    last_print = 0.0

    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
            futures = [
                pool.submit(unpack_pak, p, unpack_dir)
                for p in pak_files
            ]
            for fut in concurrent.futures.as_completed(futures):
                status, name, err = fut.result()
                done_cnt += 1
                if status == "ok":
                    ok_cnt += 1
                elif status == "skipped":
                    skip_cnt += 1
                else:
                    fail_cnt += 1
                    failed_items.append((name, err or "unknown error"))

                now = time.monotonic()
                if now - last_print >= 0.5 or done_cnt == total:
                    pct = (done_cnt / total * 100.0) if total else 100.0
                    print(
                        f"\r[解包 {done_cnt}/{total} {pct:5.1f}%] "
                        f"成功:{ok_cnt} 跳过:{skip_cnt} 失败:{fail_cnt}   ",
                        end="",
                        flush=True,
                    )
                    last_print = now
    except KeyboardInterrupt:
        print("\n[WARN] 收到中断信号，停止解包...")

    print()
    elapsed = time.monotonic() - start_ts
    print(
        f"解包完成！耗时 {elapsed:.1f}s | 成功: {ok_cnt} | 跳过: {skip_cnt} | 失败: {fail_cnt}"
    )

    if failed_items:
        fail_log = unpack_dir / "unpack_failed.txt"
        with fail_log.open("w", encoding="utf-8") as f:
            for name, err in sorted(failed_items):
                f.write(f"{name}\t{err}\n")
        print(f"解包失败列表已写入: {fail_log}")

    return 0 if fail_cnt == 0 else 2


def download_one(
    entry: WdaEntry,
    base_url: str,
    out_dir: Path,
    timeout: float,
    retries: int,
    preserve_mtime: bool,
    stop_event: threading.Event,
) -> tuple[str, str, int, str | None]:
    """
    Returns: (status, name, downloaded_bytes, error_msg)
    status in {"skipped", "ok", "failed", "aborted"}
    """
    if stop_event.is_set():
        return ("aborted", entry.name, 0, None)

    safe_name = Path(entry.name).name
    if safe_name != entry.name or not safe_name:
        return ("failed", entry.name, 0, "unsafe filename")

    dest = out_dir / safe_name
    if dest.exists():
        return ("skipped", entry.name, 0, None)

    url = base_url.rstrip("/") + "/" + urllib.parse.quote(safe_name)
    tmp_path = out_dir / f"{safe_name}.part"
    last_err: str | None = None

    for attempt in range(1, retries + 1):
        if stop_event.is_set():
            return ("aborted", entry.name, 0, None)
        try:
            req = urllib.request.Request(
                url,
                headers={"User-Agent": "HTTPDOWN"},
            )
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                downloaded = 0
                with tmp_path.open("wb") as out_f:
                    while True:
                        if stop_event.is_set():
                            out_f.close()
                            tmp_path.unlink(missing_ok=True)
                            return ("aborted", entry.name, 0, None)
                        chunk = resp.read(65536)
                        if not chunk:
                            break
                        out_f.write(chunk)
                        downloaded += len(chunk)

            warn_msg: str | None = None
            if entry.size >= 0 and downloaded != entry.size:
                warn_msg = f"size mismatch: got {downloaded}, expected {entry.size}"
            os.replace(tmp_path, dest)
            if preserve_mtime and entry.mtime_unix is not None:
                os.utime(dest, (entry.mtime_unix, entry.mtime_unix))
            return ("ok", entry.name, downloaded, warn_msg)
        except urllib.error.HTTPError as e:
            tmp_path.unlink(missing_ok=True)
            last_err = f"HTTP {e.code} {e.reason}"
            if e.code == 404:
                # 404 无需重试
                break
        except Exception as e:
            tmp_path.unlink(missing_ok=True)
            last_err = str(e)

        if attempt < retries and not stop_event.is_set():
            time.sleep(min(2.0 * attempt, 5.0))

    return ("failed", entry.name, 0, last_err)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="批量下载 wda.lst 中的所有 WDA (.pak) 资源文件"
    )
    parser.add_argument(
        "-i",
        "--input",
        type=Path,
        default=Path(DEFAULT_INPUT),
        help=f"清单文件路径，支持 .lst 或 .txt（默认: {DEFAULT_INPUT}）",
    )
    parser.add_argument(
        "-o",
        "--out",
        type=Path,
        default=Path(DEFAULT_OUTPUT),
        help=f"下载存放的子目录（默认: {DEFAULT_OUTPUT}）",
    )
    parser.add_argument(
        "-b",
        "--base-url",
        default=DEFAULT_BASE_URL,
        help=f"WDA 资源基地址（默认: {DEFAULT_BASE_URL}）",
    )
    parser.add_argument(
        "-w",
        "--workers",
        type=int,
        default=8,
        help="并发下载线程数（默认: 8）",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=30.0,
        help="单个请求超时秒数（默认: 30）",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=3,
        help="失败重试次数（默认: 3，404 不重试）",
    )
    parser.add_argument(
        "--prefix",
        default="",
        help="可选：仅下载指定前缀的文件（如 CBNB_），留空下载全部",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=0,
        help="可选：仅下载前 N 个文件用于测试（默认: 0 表示全部）",
    )
    parser.add_argument(
        "--no-mtime",
        action="store_true",
        help="不恢复清单中的原始修改时间",
    )
    parser.add_argument(
        "--unpack",
        action="store_true",
        help="下载完成后将 .pak 解包为 .idx 和 .idd 到子目录",
    )
    parser.add_argument(
        "--unpack-only",
        action="store_true",
        help="跳过下载，直接将目标目录中已有的 .pak 解包为 .idx 和 .idd",
    )
    parser.add_argument(
        "--unpack-dir",
        type=Path,
        default=None,
        help="解包输出子目录（默认: <out>/unpacked）",
    )
    args = parser.parse_args()

    unpack_dir = args.unpack_dir if args.unpack_dir is not None else (args.out / "unpacked")

    if args.unpack_only:
        if not args.out.exists():
            print(f"[ERROR] 找不到 .pak 目录: {args.out}", file=sys.stderr)
            return 1
        pak_files = sorted(
            p for p in args.out.iterdir()
            if p.is_file() and p.suffix.lower() == ".pak"
            and (not args.prefix or p.name.startswith(args.prefix))
        )
        if args.limit > 0:
            pak_files = pak_files[: args.limit]
        return run_unpack_batch(pak_files, unpack_dir, args.workers)

    if not args.input.exists():
        print(f"[ERROR] 找不到清单文件: {args.input}", file=sys.stderr)
        return 1

    entries = load_entries(args.input)
    if args.prefix:
        entries = [e for e in entries if e.name.startswith(args.prefix)]

    active_skip_prefixes = tuple(p.lower() for p in SKIP_PREFIXES if p)
    skipped_by_prefix = 0
    if active_skip_prefixes:
        kept_entries: list[WdaEntry] = []
        for e in entries:
            if e.name.lower().startswith(active_skip_prefixes):
                skipped_by_prefix += 1
            else:
                kept_entries.append(e)
        entries = kept_entries

    if args.limit > 0:
        entries = entries[: args.limit]

    args.out.mkdir(parents=True, exist_ok=True)
    total = len(entries)
    total_expected_bytes = sum(max(e.size, 0) for e in entries)
    print(
        f"清单: {args.input} | 待处理: {total} 个文件 ({format_bytes(total_expected_bytes)})"
        + (f" | 前缀过滤跳过: {skipped_by_prefix} 个" if skipped_by_prefix else "")
    )
    print(f"目标目录: {args.out.resolve()} | 并发: {args.workers} | 基地址: {args.base_url}")

    stop_event = threading.Event()
    ok_cnt = 0
    warn_cnt = 0
    skip_cnt = 0
    fail_cnt = 0
    done_cnt = 0
    dl_bytes = 0
    warn_items: list[tuple[str, str]] = []
    failed_items: list[tuple[str, str]] = []
    start_ts = time.monotonic()
    last_print = 0.0

    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
            futures = [
                pool.submit(
                    download_one,
                    entry,
                    args.base_url,
                    args.out,
                    args.timeout,
                    args.retries,
                    not args.no_mtime,
                    stop_event,
                )
                for entry in entries
            ]

            for fut in concurrent.futures.as_completed(futures):
                status, name, nbytes, err = fut.result()
                done_cnt += 1
                if status == "ok":
                    ok_cnt += 1
                    dl_bytes += nbytes
                    if err:
                        warn_cnt += 1
                        warn_items.append((name, err))
                        print(f"\n[WARN] {name}: {err}", flush=True)
                elif status == "skipped":
                    skip_cnt += 1
                elif status == "failed":
                    fail_cnt += 1
                    failed_items.append((name, err or "unknown error"))

                now = time.monotonic()
                if now - last_print >= 0.5 or done_cnt == total:
                    elapsed = max(now - start_ts, 0.001)
                    speed = dl_bytes / elapsed
                    pct = (done_cnt / total * 100.0) if total else 100.0
                    print(
                        f"\r[{done_cnt}/{total} {pct:5.1f}%] "
                        f"下载:{ok_cnt} 警告:{warn_cnt} 跳过:{skip_cnt} 失败:{fail_cnt} "
                        f"已下:{format_bytes(dl_bytes)} ({format_bytes(speed)}/s)   ",
                        end="",
                        flush=True,
                    )
                    last_print = now
    except KeyboardInterrupt:
        print("\n[WARN] 收到中断信号，正在停止未开始的任务...")
        stop_event.set()

    print()
    elapsed = time.monotonic() - start_ts
    print(
        f"完成！耗时 {elapsed:.1f}s | 成功: {ok_cnt}（含警告: {warn_cnt}） | 跳过: {skip_cnt} | 失败: {fail_cnt} | 下载总量: {format_bytes(dl_bytes)}"
    )

    if warn_items:
        warn_log = args.out / "warnings.txt"
        with warn_log.open("w", encoding="utf-8") as f:
            for name, msg in sorted(warn_items):
                f.write(f"{name}\t{msg}\n")
        print(f"警告列表已写入: {warn_log}")

    if failed_items:
        fail_log = args.out / "failed.txt"
        with fail_log.open("w", encoding="utf-8") as f:
            for name, err in sorted(failed_items):
                f.write(f"{name}\t{err}\n")
        print(f"失败列表已写入: {fail_log}")

    unpack_rc = 0
    if args.unpack and not stop_event.is_set():
        pak_files = [
            args.out / Path(e.name).name
            for e in entries
            if (args.out / Path(e.name).name).is_file()
            and Path(e.name).suffix.lower() == ".pak"
        ]
        unpack_rc = run_unpack_batch(pak_files, unpack_dir, args.workers)

    return 0 if (fail_cnt == 0 and unpack_rc == 0) else 2


if __name__ == "__main__":
    raise SystemExit(main())
