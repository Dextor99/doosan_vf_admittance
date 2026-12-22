"""Read-only consistency check for the Route B task register. No experiment imports."""
import csv
from graphlib import TopologicalSorter
from pathlib import Path
import re

DOCS = Path(__file__).resolve().parent
MAIN = {f"T{i:02d}" for i in range(1, 54)}
EXTRA = set("T21a T21b T23a T22a T23b T25a T24a T24b T25b T25c T26a T32e T38c T30a T32a T32b T32c T32d T38a T38b T50a T50b".split())


def check(rows):
    tasks = {row["编号"]: row for row in rows}
    if len(tasks) != len(rows) or tasks.keys() != MAIN | EXTRA:
        raise ValueError("任务编号有缺失、重复或未登记变化")
    graph = {}
    for key, row in tasks.items():
        if None in row or None in row.values() or not all(row[k].strip() for k in
                ("阶段", "章节", "任务", "前置任务", "交付物", "验收证据", "状态")):
            raise ValueError(f"{key} 列数或必填项错误")
        deps = set() if row["前置任务"] == "无" else set(row["前置任务"].split())
        if deps - tasks.keys():
            raise ValueError(f"{key} 未知前置 {deps - tasks.keys()}")
        graph[key] = deps
        if row["状态"] == "已完成" and not (row["完成日期"] and row["实际运行编号或路径"]):
            raise ValueError(f"{key} 缺日期或证据")
    tuple(TopologicalSorter(graph).static_order())
    for key, required in {"T22": "T21 T21a T21b", "T23a": "T23", "T22a": "T22 T23a",
                          "T23b": "T23 T22a", "T24": "T23 T23a T23b", "T25a": "T25", "T24a": "T25a T25c",
                          "T24b": "T25a T24a", "T25c": "T25a", "T25b": "T24a T24b T25c",
                          "T26": "T24a T24b T25b T25c", "T26a": "T25b", "T32a": "T25b",
                          "T32e": "T32a", "T33": "T32a T32e", "T38c": "T28", "T38b": "T38c", "T38a": "T32c T32d",
                          "T39": "T28 T30", "T41": "T40", "T42": "T41", "T46": "T45",
                          "T47": "T42 T46", "T48": "T47", "T49": "T48", "T50": "T48",
                          "T50a": "T48"}.items():
        if not set(required.split()) <= graph[key]:
            raise ValueError(f"{key} 缺少路线 B 前置项")
    return {k for k, row in tasks.items() if row["状态"] == "已完成"}


if __name__ == "__main__":
    with (DOCS / "tasks.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    done = check(rows)
    plan = (DOCS / "implementation_plan_route_b.md").read_text(encoding="utf-8")
    sections = set(re.findall(r"^#{2,3} (\d+(?:\.\d+)?)　", plan, re.M))
    for row in rows:
        if int(row["编号"][1:3]) >= 21 and row["章节"].removeprefix("V5 §") not in sections:
            raise ValueError(f"{row['编号']} 章节不存在")
    for ids, label in ((MAIN, "原编号"), (EXTRA, "字母子项")):
        print(f"{label}已完成 {len(done & ids)}/{len(ids)}")
    print("编号、章节、前置关系及必填字段检查通过。条件分支和实际验收另查决策记录。")
