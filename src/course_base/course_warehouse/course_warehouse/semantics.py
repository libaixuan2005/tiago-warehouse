"""One shared local LLM proposes symbolic orders; explicit constraints gate execution."""
from dataclasses import asdict,dataclass
import json
import re

ALIASES={'bottle':['水瓶','瓶子','瓶装水','bottle','water bottle'],'can':['易拉罐','罐子','饮料罐','can','soda can'],
         'box':['纸盒','纸箱','纸板箱','箱子','盒子','包裹','box','parcel','carton','cardboard box','paper box']}


@dataclass(frozen=True)
class Order:
    item:str
    destination:str
    robot:str='auto'
    def to_dict(self):return asdict(self)


def explicit_orders(text):
    text=text.lower().strip()
    if any(s in text for s in ['不要','或者','或许','停止','暂停','not ',' or ']):
        raise ValueError('Ambiguous, negated, or control instruction is not a delivery order')
    clauses=[s for s in re.split('[，,；;。\n]+',text) if s.strip()]
    orders=[]
    for clause in clauses:
        kinds=[kind for kind,words in ALIASES.items() if any(w in clause for w in words)]
        zones=set(z.upper() for z in re.findall(r'(?<![a-z])([abc])(?:区|区域|点|zone|\b)',clause))
        robots=re.findall(r'(?:robot\s*|机器人\s*|)([123一二三])号',clause)
        if len(kinds)!=1 or len(zones)!=1 or len(set(robots))>1:
            raise ValueError('Each order needs exactly one supported object and one destination A/B/C')
        robot='auto' if not robots else 'robot'+str({'一':1,'二':2,'三':3}.get(robots[0],robots[0]))
        orders.append(Order(kinds[0],zones.pop(),robot))
    if not orders:raise ValueError('Empty command')
    return orders


class OrderParser:
    def __init__(self,model_path,backend='qwen'):
        self.backend=backend
        if backend=='qwen':
            from course_tiago.semantics import QwenParser
            self.engine=QwenParser(model_path)

    def parse(self,text):
        expected=explicit_orders(text)
        if self.backend=='rules':return expected,{'backend':'rules','proposal':None}
        engine=self.engine
        system=('你是仓库配送指令解析器。只输出一个JSON对象，只有item和destination两个字段。'
          'item必须为bottle、can、box之一；destination必须为A、B、C之一。'
          '水瓶、瓶子对应bottle；易拉罐、罐子对应can；纸盒、纸箱、盒子对应box。'
          '例：把水瓶送到B区 -> {"item":"bottle","destination":"B"}。'
          '例：把罐子送到C区 -> {"item":"can","destination":"C"}。'
          '例：把纸盒送到A区 -> {"item":"box","destination":"A"}。'
          '机器人编号由调度器处理，不要输出机器人字段或坐标。')
        # Parse one explicit clause at a time to preserve the association between
        # each object and its destination in a multi-order command.
        clauses=[s for s in re.split('[，,；;。\n]+',text) if s.strip()]
        proposed=[];raw_outputs=[]
        for i,clause in enumerate(clauses):
            prompt=engine.tokenizer.apply_chat_template([{'role':'system','content':system},{'role':'user','content':clause}],
              tokenize=False,add_generation_prompt=True)
            inputs=engine.tokenizer(prompt,return_tensors='pt').to(engine.model.device)
            with engine.torch.inference_mode():
                tokens=engine.model.generate(**inputs,max_new_tokens=96,do_sample=False,temperature=None,top_p=None,top_k=None,
                  pad_token_id=engine.tokenizer.eos_token_id)
            raw=engine.tokenizer.decode(tokens[0,inputs.input_ids.shape[1]:],skip_special_tokens=True);raw_outputs.append(raw)
            match=re.search(r'\{[^{}]*\}',raw)
            if not match:raise ValueError('LLM did not return a JSON order object')
            value=json.loads(match.group())
            if not isinstance(value,dict) or set(value)!={'item','destination'}:
                raise ValueError('Unexpected LLM order schema')
            raw_item=str(value['item']).lower()
            canonical=[kind for kind,aliases in ALIASES.items() if raw_item==kind or raw_item in aliases]
            if len(canonical)!=1:raise ValueError('LLM proposed an unsupported object class: '+raw_item)
            value['item']=canonical[0]
            proposed.append(Order(**value,robot=expected[i].robot))
        if proposed!=expected:raise ValueError('LLM proposal disagrees with explicit object/destination constraints: '+str(raw_outputs))
        return proposed,{'backend':'qwen','proposal':raw_outputs}
