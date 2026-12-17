"""Parse explicit Chinese shelf-to-station orders using a local Qwen model."""
import argparse
import json
from pathlib import Path
import re
import time
import unicodedata

from delivery_scene import parse_orders


NUMBERS = dict(zip("一二三四五六", "123456"))
SHELF = re.compile(r"(?<![0-9一二三四五六])([1-6一二三四五六])\s*号\s*(?:货架|架)"
                   r"|货架\s*([1-6一二三四五六])(?!\d)|\bshelf\s*([1-6])\b", re.I)
STATION = re.compile(r"(?<![a-z0-9])([abc])\s*(?:分拣台|区|台|点|站|$)", re.I)
AMBIGUOUS = re.compile(r"不要|别|不送|不搬|取消|停止|改成|或者|或|随便|任一|以外|除了|如果|"
                       r"瓶|罐|积木|人|椅子|\b(?:not|or|can|bottle)\b", re.I)
PROMPT = (
    '你是仓库任务解析器。只返回一条 JSON，格式为 '
    '{"source":"shelf1","destination":"A"}。'
    '货架编号 1 到 6 写作 shelf1 到 shelf6。分拣区写作 A、B 或 C。'
    '示例：“把五号货架的箱子搬到 B 区”返回 '
    '{"source":"shelf5","destination":"B"}。'
    '示例：“二号架送往 C 台”返回 {"source":"shelf2","destination":"C"}。'
)


def extract(text):
    text = unicodedata.normalize("NFKC", text).strip()
    if len(text) > 300 or AMBIGUOUS.search(text):
        raise ValueError("指令包含否定、歧义或暂不支持的物品，请明确指定纸箱和站点")
    clauses = [part.strip() for part in re.split(r"[,;。\n]+", text) if part.strip()]
    if len(clauses) != 3:
        raise ValueError("请输入三条取送任务，用逗号分开")
    pairs = []
    for clause in clauses:
        sources = list(SHELF.finditer(clause))
        destinations = list(STATION.finditer(clause))
        if len(sources) != 1 or len(destinations) != 1 or not re.search("送|搬|配送|运", clause):
            raise ValueError(f"每单应包含取货架和去往的分拣台：{clause}")
        number = next(group for group in sources[0].groups() if group)
        pairs.append(("shelf" + NUMBERS.get(number, number), destinations[0][1].upper()))
    orders = ",".join(f"{shelf}:{station}" for shelf, station in pairs)
    parse_orders(orders)
    return clauses, pairs, orders


SEARCH = re.compile(r"有.{0,8}(?:纸箱|箱子|纸盒)|寻找|找到|找一下|找个|哪里")
SEARCH_PROMPT = (
    '只输出 JSON。用户希望查找纸箱的货架时，输出 {"action":"find","category":"box"}。'
    '示例：“去有橙色纸箱的货架旁”输出 {"action":"find","category":"box"}。'
)


def check_search(text):
    if (len(text) > 120 or AMBIGUOUS.search(text) or SHELF.search(text)
            or re.search(r"送|搬|配送|运", text) or not re.search(r"纸箱|纸盒|箱子", text)):
        raise ValueError("视觉搜索只接受不指定货架的纸箱查找指令")


def propose(engine, clause, system=PROMPT):
    messages = [{"role": "system", "content": system}, {"role": "user", "content": clause}]
    prompt = engine.tokenizer.apply_chat_template(
        messages, tokenize=False, add_generation_prompt=True)
    inputs = engine.tokenizer(prompt, return_tensors="pt").to(engine.model.device)
    with engine.torch.inference_mode():
        tokens = engine.model.generate(
            **inputs, max_new_tokens=48, do_sample=False,
            temperature=None, top_p=None, top_k=None,
            pad_token_id=engine.tokenizer.eos_token_id)
    return engine.tokenizer.decode(tokens[0, inputs.input_ids.shape[1]:], skip_special_tokens=True)


def decode(raw):
    try:
        return json.loads(raw.strip().removeprefix("```json").removesuffix("```").strip())
    except ValueError as exc:
        raise ValueError(f"模型没有输出有效 JSON：{raw}") from exc


def parse_instruction(text, generate):
    clauses, pairs, orders = extract(text)
    raw_outputs = []
    for clause, (source, destination) in zip(clauses, pairs):
        raw = generate(clause)
        raw_outputs.append(raw)
        result = decode(raw)
        if result != {"source": source, "destination": destination}:
            raise ValueError(f"模型输出与指令不一致：{clause} → {raw}")
    return orders, raw_outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("instruction")
    args = parser.parse_args()
    start = time.monotonic()
    try:
        search = bool(SEARCH.search(args.instruction))
        if search:
            check_search(args.instruction)
        else:
            extract(args.instruction)
        from course_tiago.semantics import QwenParser

        engine = QwenParser(args.model)
        if search:
            raw = propose(engine, args.instruction, SEARCH_PROMPT)
            if decode(raw) != {"action": "find", "category": "box"}:
                raise ValueError(f"模型输出与查找任务不一致：{raw}")
            result = dict(intent="search", outputs=[raw])
        else:
            orders, outputs = parse_instruction(
                args.instruction, lambda text: propose(engine, text))
            result = dict(intent="delivery", orders=orders, outputs=outputs)
    except (ValueError, OSError, ImportError, RuntimeError) as exc:
        parser.exit(1, f"语义指令未执行：{exc}\n")
    result.update(device=str(engine.model.device), elapsed_s=time.monotonic() - start)
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
