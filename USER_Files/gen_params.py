#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 params.yaml 生成成 params_generated.h。

    python gen_params.py params.yaml params_generated.h

认识 key: value 的嵌套结构、# 注释、数字和 true/false。
数值可以写简单算术表达式（比单调一长串小数可读）:
    4.0f * PI / 3.0f        # PI 是圆周率, 数值后的 f 后缀可省略
    3591.0f / 187.0f        # + - * / ** 和括号
    30deg / 30° / 30度       # 角度直接写, 自动换成 30*PI/180 弧度
    sin45 / cos30 / tan22.5 # 三角函数简写, 数字就是角度(度), 生成 float
支持行内列表，例如 [0.15, 0.15, 0.15, 0.15]，生成同长度的 constexpr 数组。
不支持多行块列表和引号字符串 —— 故意做窄, STM32 构建里不塞完整 yaml 解析器。

生成的名字是路径按 _ 连接：motor.c620.power_k0 -> Params::motor_c620_power_k0
每个参数前的最后一行注释（或同一行的行尾注释）会带到生成头文件的对应常量后面。
"""

import ast
import math
import re
import sys

INT_RE = re.compile(r"[-+]?\d+$")
FLOAT_RE = re.compile(r"[-+]?(\d+\.\d*|\.\d+|\d+)([eE][-+]?\d+)?$")
TRIG_SHORT_RE = re.compile(r"\b(sin|cos|tan)(\d+(?:\.\d+)?)(?![A-Za-z0-9_])")
DEGREE_LITERAL_RE = re.compile(r"(?<![\w.])(\d+(?:\.\d+)?|\.\d+)\s*(?:deg|°|度)")
_EXPR_CONST = {"PI": math.pi, "pi": math.pi}
_EXPR_TRIG = {"sin": math.sin, "cos": math.cos, "tan": math.tan}


def strip_comment(line):
    idx = line.find("#")
    return line if idx < 0 else line[:idx]


def _eval_expression(text, lineno):
    """只允许数字、PI、四则/乘方和 sin45 这类角度简写的安全算术表达式。"""
    # 允许 C++ 风格的 4.0f 后缀（仅去掉数值后紧跟的小写/大写 f）
    src = re.sub(r"(?<=\d)[fF]\b", "", text.strip())
    src = DEGREE_LITERAL_RE.sub(lambda m: "(%s * pi / 180.0)" % m.group(1), src)

    def trig_degree(m):
        radians = math.radians(float(m.group(2)))
        return repr(_EXPR_TRIG[m.group(1)](radians))

    src = TRIG_SHORT_RE.sub(trig_degree, src)
    try:
        node = ast.parse(src, mode="eval").body
    except SyntaxError:
        raise ValueError("第 %d 行：表达式写法看不懂 %r" % (lineno, text.strip()))

    def ev(n):
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)) and not isinstance(n.value, bool):
            return float(n.value)
        if isinstance(n, ast.Name):
            if n.id in _EXPR_CONST:
                return _EXPR_CONST[n.id]
            raise ValueError("第 %d 行：表达式里不认识的常量 %s（可用 PI）" % (lineno, n.id))
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.UAdd, ast.USub)):
            v = ev(n.operand)
            return v if isinstance(n.op, ast.UAdd) else -v
        if isinstance(n, ast.BinOp) and isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div, ast.Pow)):
            a, b = ev(n.left), ev(n.right)
            if isinstance(n.op, ast.Add): return a + b
            if isinstance(n.op, ast.Sub): return a - b
            if isinstance(n.op, ast.Mult): return a * b
            if isinstance(n.op, ast.Div):
                if b == 0.0:
                    raise ValueError("第 %d 行：表达式除以 0" % lineno)
                return a / b
            return a ** b
        raise ValueError("第 %d 行：表达式只允许数字、PI、+ - * / **、括号和 sin45/cos30/tan22.5"
                         % lineno)

    def to_cpp(n):
        """把同一棵 AST 还原成 C++ 常量表达式；只用 float 字面量、kPi 和四则运算。"""
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)) and not isinstance(n.value, bool):
            return repr(float(n.value)) + "f"
        if isinstance(n, ast.Name) and n.id in _EXPR_CONST:
            return "kPi"
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.UAdd, ast.USub)):
            inner = to_cpp(n.operand)
            if inner is None:
                return None
            return "(%s%s)" % ("-" if isinstance(n.op, ast.USub) else "+", inner)
        if isinstance(n, ast.BinOp):
            if not isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
                return None   # C++ 没有 ** 运算符, 这种直接写求值后的数
            a, b = to_cpp(n.left), to_cpp(n.right)
            if a is None or b is None:
                return None
            op = {ast.Add: "+", ast.Sub: "-", ast.Mult: "*", ast.Div: "/"}[type(n.op)]
            return "(%s %s %s)" % (a, op, b)
        return None

    value = ev(node)
    if not math.isfinite(value):
        raise ValueError("第 %d 行：表达式结果不是有限数" % lineno)
    return ("float", value, to_cpp(node))


def parse_scalar(text, lineno):
    s = text.strip()
    if s.startswith("[") or s.endswith("]"):
        if not (s.startswith("[") and s.endswith("]")):
            raise ValueError("第 %d 行：列表要用 [a, b, c] 完整括号" % lineno)
        body = s[1:-1].strip()
        if not body:
            raise ValueError("第 %d 行：列表不能为空" % lineno)
        kinds = set()
        vals = []
        exprs = []
        for part in body.split(","):
            item = parse_scalar(part.strip(), lineno)
            if item[0] not in ("int", "float", "bool"):
                raise ValueError("第 %d 行：不支持嵌套列表" % lineno)
            kinds.add(item[0])
            vals.append(item[1])
            exprs.append(item[2] if len(item) > 2 else None)
        if len(kinds) != 1:
            raise ValueError("第 %d 行：列表元素类型必须一致" % lineno)
        kind = next(iter(kinds))
        return (kind + "_list", vals, exprs)
    low = s.lower()
    if low in ("true", "yes", "on"):
        return ("bool", True)
    if low in ("false", "no", "off"):
        return ("bool", False)
    if INT_RE.match(s):
        return ("int", int(s))
    if FLOAT_RE.match(s):
        return ("float", float(s), None)
    return _eval_expression(s, lineno)


def parse(text):
    root = {}
    stack = [(-1, root)]
    pending_comments = []
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = strip_comment(raw).rstrip()
        inline_comment = raw[len(line):].lstrip(" #").strip() if "#" in raw else ""
        if not line.strip():
            if inline_comment:
                pending_comments.append(inline_comment)
            else:
                pending_comments = []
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
            scalar = parse_scalar(value, lineno)
            kind, val = scalar[0], scalar[1]
            expr = scalar[2] if len(scalar) > 2 else None
            # 行尾注释优先；没有就用紧挨着参数的前导注释第一行(通常是总说明)。
            doc = inline_comment or (pending_comments[0] if pending_comments else "")
            parent[key] = (kind, val, expr, doc)
            pending_comments = []
        else:
            child = {}
            parent[key] = child
            stack.append((indent, child))
            pending_comments = []

    return root


def flatten(node, prefix, out, group):
    for key, value in node.items():
        name = ("%s_%s" % (prefix, key)) if prefix else key
        if isinstance(value, dict):
            flatten(value, name, out, group if prefix else key)
        else:
            kind, val, expr, doc = value
            out.append((group, name, kind, val, expr, doc))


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
    lines.append("    // 圆周率, 仅用于计算下面的 constexpr 表达式；单精度与原工程 PI 宏一致。")
    lines.append("    constexpr float kPi = 3.14159265358979323846f;")

    current_group = None
    for group, name, kind, val, expr, doc in flat:
        if group != current_group:
            if current_group is not None:
                lines.append("")
            lines.append("    // ── %s ──" % group)
            current_group = group

        if kind == "bool":
            literal = "true" if val else "false"
            decl = "constexpr bool %s = %s;" % (name, literal)
        elif kind == "int":
            decl = "constexpr int %s = %d;" % (name, val)
        elif kind.endswith("_list"):
            base = kind[:-5]
            items = []
            for idx, item in enumerate(val):
                if base == "bool":
                    items.append("true" if item else "false")
                elif base == "int":
                    items.append("%d" % item)
                elif expr is not None and expr[idx] is not None:
                    items.append(expr[idx])
                else:
                    items.append("%sf" % repr(float(item)).rstrip("f"))
            ctype = {"float": "float", "int": "int", "bool": "bool"}[base]
            decl = "constexpr %s %s[%d] = {%s};" % (ctype, name, len(val), ", ".join(items))
        elif expr is not None:
            # 保留 yaml 里写的人能看懂的原式, 由 C++ 自己求值。
            decl = "constexpr float %s = %s;" % (name, expr)
        else:
            text = repr(float(val))
            decl = "constexpr float %s = %sf;" % (name, text.rstrip("f"))
        if not doc:
            raise ValueError("参数 %s 没有注释；在 yaml 里给它前面或行尾写一条注释" % name)
        lines.append("    %s  // %s" % (decl, doc.replace("\n", " ").strip()))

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
    for group, name, kind, val, expr, doc in flat:
        if name in seen:
            sys.exit("参数名撞了: %s" % name)
        seen[name] = True

    header = render(flat, yaml_path.replace("\\", "/").split("/")[-1])

    with open(header_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(header)

    print("生成 %s，共 %d 个参数" % (header_path, len(flat)))


if __name__ == "__main__":
    main()
