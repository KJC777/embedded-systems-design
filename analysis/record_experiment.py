import argparse
import csv
import os
import re
import statistics
import subprocess
import sys
from collections import defaultdict
from datetime import datetime
from pathlib import Path
import serial

PORT = "COM3"
BAUD = 115200

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[mK]")
TICK_RE = re.compile(r"CSV_TICK,([^|\r\n]+)")
EVENT_RE = re.compile(r"CSV_EVENT,([^\r\n]+)")


def run_build_and_flash(port: str):
    idf_path = os.environ.get("IDF_PATH")
    if not idf_path:
        print("找不到 IDF_PATH 環境變數，請在 VS Code 的「ESP-IDF Terminal」中執行。")
        sys.exit(1)

    idf_py = Path(idf_path) / "tools" / "idf.py"
    cmd = [sys.executable, str(idf_py), "-p", port, "build", "flash"]
    print(f"=== 開始編譯與燒錄 ({port}) ===")
    result = subprocess.run(cmd)
    if result.returncode != 0:
        print("\n編譯或燒錄失敗，已中止錄製。")
        sys.exit(result.returncode)
    print("=== 燒錄完成，立即接手監看與錄製 ===\n")


def fmt_mean_sd(values: list[float]) -> str:
    if not values:
        return "N/A"
    mean = statistics.mean(values)
    sd = statistics.stdev(values) if len(values) >= 2 else 0.0
    return f"{mean:.2f} ± {sd:.2f} ms (n={len(values)})"


def build_summary(tag: str, events_by_target: dict, high_rtt: list[int], recovered_rtt: list[int], all_down_count: int) -> str:
    lines = [
        f"=== 實驗統計摘要 ({tag}) ===",
        f"全斷線警報觸發次數 (進入 ALL_DOWN): {all_down_count}",
        "",
    ]
    if not events_by_target:
        lines.append("（本次錄製無 CSV_EVENT 紀錄）")
    else:
        for target, rows in events_by_target.items():
            detects = [r[0] for r in rows]
            switches = [r[1] for r in rows]
            totals = [r[2] for r in rows]
            lines.append(f"[目標線路: {target}]")
            lines.append(f"  Detect_ms : {fmt_mean_sd(detects)}")
            lines.append(f"  Switch_ms : {fmt_mean_sd(switches)}")
            lines.append(f"  Total_ms  : {fmt_mean_sd(totals)}")
            lines.append("")

    if high_rtt or recovered_rtt:
        lines.append("[RTT 切換前後參考 (由 CSV_TICK 統計)]")
        lines.append(f"  劣化期間平均 RTT (超過 100ms 有效值) : {fmt_mean_sd(high_rtt)}")
        lines.append(f"  備用線恢復後平均 RTT (NORMAL 且正常) : {fmt_mean_sd(recovered_rtt)}")
    return "\n".join(lines)


def record_serial(port: str, baud: int, tag: str):
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path("experiment_logs")
    out_dir.mkdir(exist_ok=True)

    prefix = f"{tag}_{ts}"
    log_path = out_dir / f"{prefix}_raw.txt"
    tick_path = out_dir / f"{prefix}_ticks.csv"
    event_path = out_dir / f"{prefix}_events.csv"
    summary_path = out_dir / f"{prefix}_summary.txt"

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False

    try:
        ser.open()
    except serial.SerialException as e:
        print(f"無法開啟 {PORT}：{e}")
        print("請確認已關閉 VS Code 內開啟中的 ESP-IDF Monitor 分頁。")
        sys.exit(1)

    run_no = 1
    seen_data = False
    tick_count = 0
    event_count = 0
    all_down_count = 0
    events_by_target = defaultdict(list)
    high_rtt = []
    recovered_rtt = []
    buf = b""

    print(f"=== 開始錄製 [{tag}] ({port} @ {baud}) ===")
    print(f"輸出前綴 : {out_dir / prefix}_*")
    print("按板子 RST 會自動累加 Run_No；按 Ctrl+C 結束並產出平均與標準差。\n")

    with (
        open(log_path, "w", encoding="utf-8", newline="\n") as log_f,
        open(tick_path, "w", encoding="utf-8-sig", newline="") as tick_f,
        open(event_path, "w", encoding="utf-8-sig", newline="") as event_f,
    ):
        tick_writer = csv.writer(tick_f)
        event_writer = csv.writer(event_f)

        tick_writer.writerow(["Run_No", "Time_s", "State", "Active_Line", "Ping_ms", "ADC_Main", "ADC_Backup"])
        event_writer.writerow(["Run_No", "Trial_ID", "Target_Line", "Detect_ms", "Switch_ms", "Total_ms"])
        tick_f.flush()
        event_f.flush()

        try:
            while True:
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk

                while b"\n" in buf:
                    raw_line, buf = buf.split(b"\n", 1)
                    line = raw_line.decode("utf-8", errors="replace").rstrip("\r")

                    print(line, flush=True)

                    clean = ANSI_RE.sub("", line)
                    log_f.write(clean + "\n")
                    log_f.flush()

                    if "智慧網路容錯系統啟動" in clean and seen_data:
                        run_no += 1
                        print(f"\n>>> [偵測到 ESP32 重開機，切換至第 {run_no} 輪 (Run_No={run_no})] <<<\n")

                    if "[警報鎖定]" in clean:
                        all_down_count += 1

                    m_tick = TICK_RE.search(clean)
                    if m_tick:
                        row = [c.strip() for c in m_tick.group(1).split(",")]
                        if len(row) == 6:
                            tick_writer.writerow([run_no] + row)
                            tick_f.flush()
                            tick_count += 1
                            seen_data = True

                            state, active_line = row[1], row[2]
                            try:
                                ping_ms = int(row[3])
                                if ping_ms > 100 and state == "NORMAL":
                                    high_rtt.append(ping_ms)
                                elif 0 <= ping_ms <= 100 and state == "NORMAL" and active_line == "BACKUP_4578":
                                    recovered_rtt.append(ping_ms)
                            except ValueError:
                                pass

                    m_evt = EVENT_RE.search(clean)
                    if m_evt:
                        row = [c.strip() for c in m_evt.group(1).split(",")]
                        if len(row) == 5:
                            event_writer.writerow([run_no] + row)
                            event_f.flush()
                            event_count += 1
                            seen_data = True

                            target_line = row[1]
                            try:
                                events_by_target[target_line].append(
                                    (float(row[2]), float(row[3]), float(row[4]))
                                )
                            except ValueError:
                                pass
        except KeyboardInterrupt:
            summary_text = build_summary(tag, events_by_target, high_rtt, recovered_rtt, all_down_count)
            summary_path.write_text(summary_text + "\n", encoding="utf-8")
            print(f"\n=== 錄製結束：寫入 {tick_count} 筆 TICK、{event_count} 筆 EVENT ===")
            print(summary_text)
            print(f"\n統計摘要已存至：{summary_path}")
        finally:
            ser.close()


def main():
    parser = argparse.ArgumentParser(description="ESP32-P4 實驗一／實驗二數據同步錄製與統計工具")
    parser.add_argument("--tag", default="exp", help="實驗分組標籤 (例如 exp1_single, exp2_250ms)")
    parser.add_argument("--flash", action="store_true", help="錄製前先執行 idf.py build flash")
    parser.add_argument("-p", "--port", default=PORT, help=f"序列埠名稱 (預設: {PORT})")
    args = parser.parse_args()

    if args.flash:
        run_build_and_flash(args.port)

    record_serial(args.port, BAUD, args.tag)


if __name__ == "__main__":
    main()