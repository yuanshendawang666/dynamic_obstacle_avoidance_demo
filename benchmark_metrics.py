"""Statistics for independent static-obstacle simulation trials (standard library only)."""
import csv
import io
import json
import math
import statistics
from pathlib import Path


CASES = [
    dict(id="empty", name="空场景", no_obstacle=True, y=0., half_width=.48),
    dict(id="center", name="箱子居中", no_obstacle=False, y=0., half_width=.48),
    dict(id="left", name="箱子左偏", no_obstacle=False, y=.45, half_width=.48),
    dict(id="right", name="箱子右偏", no_obstacle=False, y=-.45, half_width=.48),
    dict(id="narrow", name="窄箱", no_obstacle=False, y=0., half_width=.30),
    dict(id="wide", name="宽箱", no_obstacle=False, y=0., half_width=.65),
]


def atomic_text(path, content):
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(content, encoding="utf-8")
    temporary.replace(path)


def save_json(path, value):
    atomic_text(path, json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def number(value):
    return (float(value) if isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value >= 0 else None)


def normalize(report, returncode, process_status):
    """Missing values remain missing; a process failure can never become a success."""
    mapping = dict(path_m="traveled_m", sim_seconds="sim_seconds", wall_seconds="wall_seconds",
                   goal_error_m="goal_error_m", slam_rmse_m="slam_position_rmse_m",
                   odometry_rmse_m="odometry_position_rmse_m",
                   contact_steps="robot_environment_contact_steps",
                   collision_events="robot_environment_collision_events")
    row = {key: number(report.get(source)) for key, source in mapping.items()}
    events = report.get("events")
    row["recovery_events"] = (sum(e.get("phase") == "RECOVER_CLEARANCE"
                                  for e in events if isinstance(e, dict))
                               if isinstance(events, list) else None)
    if row["collision_events"] is None and row["contact_steps"] == 0:
        row["collision_events"] = 0
    valid = all(row[k] is not None for k in
                ("path_m", "sim_seconds", "wall_seconds", "goal_error_m",
                 "slam_rmse_m", "contact_steps"))
    claimed = report.get("success") is True
    success = (claimed and valid and returncode == 0 and process_status == "completed"
               and report.get("phase") == "DONE" and not report.get("failure")
               and row["contact_steps"] == 0 and row["goal_error_m"] <= .25)
    status = process_status
    if process_status == "completed":
        status = "success" if success else ("failed" if valid and not claimed else "invalid_report")
    row.update(success=success, status=status, failure=report.get("failure") or
               ("" if success else status))
    return row


def stat(rows, key):
    values = [r[key] for r in rows if number(r.get(key)) is not None]
    return dict(n=len(values), mean=statistics.mean(values) if values else None,
                std=statistics.stdev(values) if len(values) > 1 else None)


def aggregate(rows, planned):
    successful = [r for r in rows if r["success"]]
    result = dict(planned=planned, attempted=len(rows), pending=planned-len(rows),
                  successes=len(successful),
                  success_rate=len(successful)/len(rows) if rows else None,
                  collided_trials=sum((r.get("contact_steps") or 0) > 0 for r in rows))
    for key in ("collision_events", "contact_steps"):
        values = [r[key] for r in rows if number(r.get(key)) is not None]
        result[key + "_sum"] = sum(values) if values else None
        result[key + "_n"] = len(values)
    result["all_attempts"] = {k: stat(rows, k) for k in
                             ("path_m", "sim_seconds", "wall_seconds", "slam_rmse_m",
                              "odometry_rmse_m", "goal_error_m", "recovery_events")}
    result["successful_attempts"] = {k: stat(successful, k) for k in
                                    ("path_m", "sim_seconds", "wall_seconds")}
    return result


def csv_text(rows):
    if not rows:
        return ""
    fields = list(rows[0])
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    writer.writerows(rows)
    return "\ufeff" + stream.getvalue()


def summarize(root):
    root = Path(root)
    protocol = json.loads((root/"protocol.json").read_text(encoding="utf-8"))
    rows = []
    for case in protocol["cases"]:
        for seed in protocol["seeds"]:
            receipt = root/"runs"/case["id"]/f"seed_{seed}"/"result.json"
            if receipt.exists():
                rows.append(json.loads(receipt.read_text(encoding="utf-8")))
    overall = aggregate(rows, len(protocol["cases"])*len(protocol["seeds"]))
    grouped, flat = {}, []
    for case in protocol["cases"]:
        stats = aggregate([r for r in rows if r["case_id"] == case["id"]], len(protocol["seeds"]))
        grouped[case["id"]] = stats
        item = dict(case_id=case["id"], name=case["name"],
                    box_width_m=0 if case["no_obstacle"] else 2*case["half_width"],
                    box_y_m=case["y"])
        item.update({k: v for k, v in stats.items() if not isinstance(v, dict)})
        for scope in ("all_attempts", "successful_attempts"):
            for metric, values in stats[scope].items():
                for field, value in values.items():
                    item[f"{scope}_{metric}_{field}"] = value
        flat.append(item)
    save_json(root/"summary.json", dict(overall=overall, cases=grouped))
    atomic_text(root/"runs.csv", csv_text(rows))
    atomic_text(root/"case_summary.csv", csv_text(flat))
    def fmt(value):
        return "—" if value is None else f"{value:.3f}"
    lines = ["# 静态绕障测试", "",
             f"计划 {overall['planned']} 次；已尝试 {overall['attempted']} 次；待运行 {overall['pending']} 次。",
             "", "成功率以所有已尝试任务为分母，超时、崩溃和无效报告均计失败。待运行任务单独列出。",
             "路径长度与完成时间采用成功任务；定位 RMSE 和恢复次数采用所有有有效测量的任务。",
             "时间单位为秒，距离单位为米。仿真时间与实际等待时间分别统计。", "",
             "|场景|成功/已尝试|成功率|碰撞事件合计|碰撞任务数|成功平均路径|成功平均仿真时间|平均定位 RMSE|平均恢复次数|",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for case in protocol["cases"]:
        s = grouped[case["id"]]
        rate = "—" if s["success_rate"] is None else f"{s['success_rate']:.1%}"
        lines.append("|" + "|".join([case["name"], f"{s['successes']}/{s['attempted']}", rate,
            fmt(s["collision_events_sum"]), str(s["collided_trials"]),
            fmt(s["successful_attempts"]["path_m"]["mean"]),
            fmt(s["successful_attempts"]["sim_seconds"]["mean"]),
            fmt(s["all_attempts"]["slam_rmse_m"]["mean"]),
            fmt(s["all_attempts"]["recovery_events"]["mean"])]) + "|")
    lines += ["", "CSV 中同时提供全部尝试与成功任务的均值、样本标准差和有效样本数；缺失测量留空。",
              "碰撞事件指接触从无到有的一段连续区间；接触步数另列。当前仿真首次碰撞即终止。",
              "恢复次数指进入 RECOVER_CLEARANCE 的次数，不含普通重规划和原地等待。",
              "正 y 为左偏（相对初始朝向 +x）；箱体 x 方向长度固定 0.84 m。",
              "这是带噪声的虚拟激光与里程计仿真测试，不代表真实机器狗验证。"]
    atomic_text(root/"summary.md", "\n".join(lines) + "\n")
    return overall
