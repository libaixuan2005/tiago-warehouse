"""Constrained Chinese orders. A disagreement stops launch before any robot moves."""
import json
import re
import sys
import time
import unicodedata
from pathlib import Path

PROMPT = """你是仓库机器人。只输出一行JSON，禁止解释。action只能是deliver、audit、patrol、find。
有送往、送到、配送时一律选择deliver，即使先要求寻找或盘点。zones按目的地顺序写成大写字母，不允许补充原文不存在的字母。没有目的地时zones必须为空字符串。
先检查货架找到纸箱，分别送往A、B、C区 -> {"action":"deliver","zones":"ABC"}
把纸箱分别送到A、B区 -> {"action":"deliver","zones":"AB"}
把纸箱分别送到A、B、C区 -> {"action":"deliver","zones":"ABC"}
检查仓库，找到三个箱子，分别送到C、A、B区 -> {"action":"deliver","zones":"CAB"}
往B区送一箱 -> {"action":"deliver","zones":"B"}
巡逻并上报纸箱 -> {"action":"patrol","zones":""}
盘点所有货架 -> {"action":"audit","zones":""}
寻找有箱子的货架 -> {"action":"find","zones":""}"""


def validate(text):
    text = unicodedata.normalize('NFKC',text).strip().upper()
    if (not text or len(text)>180 or re.search(
            r'不|(?<!分)别|禁止|取消|停|或|任意|除了|如果|瓶|罐|行人|椅|红色|蓝色|绿色|第|号架|号货架|货架\s*\d|[D-Z]|改为|忽略|[{}]',text)):
        raise ValueError('指令含歧义、指定来源或不支持的目标')
    zones = ''.join(re.findall('[ABC]',text))
    if re.search('送|搬|运|配送|发往',text):
        if not (1<=len(zones)<=9 and '箱' in text):
            raise ValueError('请指定纸箱和 A/B/C 台位')
        numbers = re.findall(r'([零一二两三四五六七八九十\d]+)\s*(?:个|只)?(?:纸)?箱',text)
        for n in numbers:
            if n.isdecimal():
                count = int(n)
            elif len(n)==1:
                count = '零一二三四五六七八九十'.find(n.replace('两','二'))
            else:
                raise ValueError('数量不明确')
            if count!=len(zones):
                raise ValueError('纸箱数量与目的地数不一致')
        action = 'deliver'
    elif zones:
        raise ValueError('未明确配送动作')
    elif '巡' in text:
        action = 'patrol'
    elif re.search('盘点|清点|检查库存',text):
        action = 'audit'
    elif '箱' in text and re.search('找|寻找|有|搜索',text):
        action = 'find'
    else:
        raise ValueError('请说明盘点、巡逻、找箱或配送任务')
    return dict(action=action,zones=zones)


def parse(text,generate):
    expected = validate(text)
    # Multi-clause requests can mention searching first. Ask again about just the
    # final motion clause, always checking the answer against the entire request.
    candidates = [text]
    clause = re.search(r'(?:送往|送到|送至|配送到|送去|搬到)([^，。]+(?:，[^。]+)*)$',text)
    if clause and expected['action']=='deliver':
        candidates.append('把纸箱分别送到'+clause[1])
    proposals = []
    for query in dict.fromkeys(candidates):
        raw = generate(query)
        proposals.append(dict(query=query,raw=raw))
        try:
            result = json.loads(raw.strip().removeprefix('```json').removesuffix('```').strip())
        except ValueError:
            continue
        if result == {'action':'find','category':'box'}:
            result = dict(action='find',zones='')
        if result == expected:
            return dict(instruction=text,backend='qwen',raw=raw,proposals=proposals,**result)
    if expected['action']=='deliver' and 1<len(expected['zones'])<=9:
        confirmed = []
        for z in expected['zones']:
            query = '请把纸箱送往'+z+'区'
            fragment = generate(query)
            proposals.append(dict(query=query,raw=fragment))
            if json.loads(fragment.strip())!={'action':'deliver','zones':z}:
                break
            confirmed.append(z)
        if ''.join(confirmed)==expected['zones']:
            return dict(instruction=text,backend='qwen',raw=[p['raw'] for p in proposals[-len(confirmed):]],
                        proposals=proposals,split_verified=True,action='deliver',zones=''.join(confirmed))
    raise ValueError('模型提议与原句不一致，未执行 '+raw)


def engine(model):
    from course_tiago.semantics import QwenParser
    from semantic_orders import propose, SEARCH_PROMPT
    qwen = QwenParser(model)
    def infer(text):
        if re.search(r'找|搜索|有.*箱',text) and not re.search('巡|送|运|搬',text):
            raw = propose(qwen,text,SEARCH_PROMPT)
            return raw
        return propose(qwen,text,PROMPT)
    return infer


if __name__=='__main__':
    from warehouse_simulation_v2 import legacy
    start = time.monotonic()
    validate(sys.argv[2])
    receipt = parse(sys.argv[2],engine(Path(sys.argv[1])))
    receipt.update(elapsed_s=time.monotonic()-start)
    print(json.dumps(receipt,ensure_ascii=False))
