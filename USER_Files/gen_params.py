#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 params.yaml 生成成 params_generated.h。

    python gen_params.py params.yaml params_generated.h

只认识 key: value 的嵌套结构、# 注释、数字和 true/false。
不支持列表、不支持引号字符串 —— 故意做窄，因为固件里不需要完整的 yaml 语义，
而一个几百行的第三方 yaml 解析器塞进 STM32 工程只会让构建变脆。

生成的名字是路径按 _ 连接：motor.c620.power_k0 -> Params::motor_c620_power_k0
"""

import re
import sys

INT_RE = re.compile(r"[-+]?\d+$")
FLOAT_RE = re.compile(r"[-+]?(\d+\.\d*|\.\d+|\d+)([eE][-+]?\d+)?$")


def strip_comment(line):
    idx = line.find("#")
    return line if idx < 0 else line[:idx]


def parse_scalar(text, lineno):
    s = text.strip()
    low = s.lower()
    if low in ("true", "yes", "on"):
        return ("bool", True)
    if low in ("false", "no", "off"):
        return ("bool", False)
    if INT_RE.match(s):
        return ("int", int(s))
    if FLOAT_RE.match(s):
        return ("float", float(s))
    raise ValueError("第 %d 行：认不出的值 %r（只支持数字和 true/false）" % (lineno, s))


def parse(text):
    root = {}
    stack = [(-1, root)]
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = strip_comment(raw).rstrip()
        if not line.strip():
            continue
        stripped = line.lstrip(" ")
        indent = len(line) - len(stripped)
        if stripped.startswith("\t"):
            raise ValueError("第 %d 行：用了 Tab 缩进，改成空格" % lineno)
        if ":" not in stripped:
            raise ValueError("第 %d 行：没有冒号" % lineno)

        key, _, value = stripped.partition(":")
        key = key.strip()
        if not re.fullmatch(r"[a-z][a-z0-9_]*", key):
            raise ValueError("第 %d 行：键名 %r 只允许小写字母、数字、下划线，且以字母开头"
                             % (lineno, key))

        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        parent = stack[-1][1]
        if key in parent:
            raise ValueError("第 %d 行：%s 在同一个父节点下重复了" % (lineno, key))

        if value.strip():
            parent[key] = parse_scalar(value, lineno)
        else:
            child = {}
            parent[key] = child
            stack.append((indent, child))

    return root


def flatten(node, prefix, out, group):
    for key, value in node.items():
        name = ("%s_%s" % (prefix, key)) if prefix else key
        if isinstance(value, dict):
            flatten(value, name, out, group if prefix else key)
        else:
            kind, val = value
            out.append((group, name, kind, val))


def render(flat, source_name):
    lines = []
    lines.append("// 这个文件由 gen_params.py 从 %s 生成，不要手改。" % source_name)
    lines.append("// 改参数请去改 yaml，然后重新编译。")
    lines.append("")
    lines.append("#ifndef PARAMS_GENERATED_H")
    lines.append("#define PARAMS_GENERATED_H")
    lines.append("")
    lines.append("namespace Params")
    lines.append("{")

    current_group = None
    for group, name, kind, val in flat:
        if group != current_group:
            if current_group is not None:
                lines.append("")
            lines.append("    // ── %s ──" % group)
            current_group = group

        if kind == "bool":
            literal = "true" if val else "false"
            lines.append("    constexpr bool %s = %s;" % (name, literal))
        elif kind == "int":
            lines.append("    constexpr int %s = %d;" % (name, val))
        else:
            text = repr(float(val))
            lines.append("    constexpr float %s = %sf;" % (name, text.rstrip("f")))

    lines.append("}")
    lines.append("")
    lines.append("#endif")
    lines.append("")
    return "\n".join(lines)


def main():
    if len(sys.argv) != 3:
        sys.exit("用法: python gen_params.py <params.yaml> <输出头文件>")

    yaml_path, header_path = sys.argv[1], sys.argv[2]
    with open(yaml_path, "r", encoding="utf-8") as f:
        text = f.read()

    tree = parse(text)
    flat = []
    flatten(tree, "", flat, "")

    if not flat:
        sys.exit("%s 里一个参数都没有" % yaml_path)

    seen = {}
    for group, name, kind, val in flat:
        if name in seen:
            sys.exit("参数名撞了: %s" % name)
        seen[name] = True

    header = render(flat, yaml_path.replace("\\", "/").split("/")[-1])

    with open(header_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(header)

    print("生成 %s，共 %d 个参数" % (header_path, len(flat)))


if __name__ == "__main__":
    main()
