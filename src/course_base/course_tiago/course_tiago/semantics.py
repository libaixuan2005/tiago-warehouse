"""Natural language -> a validated symbolic task; never LLM joint commands."""
from dataclasses import asdict, dataclass
import json
import re


@dataclass(frozen=True)
class Task:
    color: str
    destination: str
    action: str = 'fetch'

    def to_dict(self):
        return asdict(self)


def validate(data):
    if not isinstance(data,dict) or set(data)-{'color','destination','action'}:
        raise ValueError('Task schema contains unknown fields')
    if data.get('color') not in ('red','green','blue'):
        raise ValueError('Target must be one of red, green, blue')
    if data.get('destination') not in ('A','B') or data.get('action','fetch')!='fetch':
        raise ValueError('Destination must be A or B and action must be fetch')
    return Task(data['color'],data['destination'])


def parse_rules(text):
    text=text.lower()
    if any(word in text for word in ['黄','yellow','紫','purple','不要','别拿','not ','instead','或','或者']):
        raise ValueError('Unsupported color, negation, or ambiguous instruction')
    aliases={'red':('红','red'),'green':('绿','green'),'blue':('蓝','blue')}
    colors=[color for color,words in aliases.items() if any(w in text for w in words)]
    zones=re.findall(r'(?<![a-z])([ab])(?:区|区域|点|zone|\b)',text)
    zones=set(zone.upper() for zone in zones)
    if len(colors)!=1 or len(zones)!=1:
        raise ValueError('Specify exactly one block color and one destination A/B')
    return Task(colors[0],zones.pop())


class QwenParser:
    def __init__(self, model_path):
        import torch
        from transformers import AutoModelForCausalLM, AutoTokenizer
        self.torch=torch
        self.tokenizer=AutoTokenizer.from_pretrained(model_path,local_files_only=True)
        self.model=AutoModelForCausalLM.from_pretrained(model_path,local_files_only=True,
                    torch_dtype=torch.float16 if torch.cuda.is_available() else torch.float32)
        self.model.to('cuda' if torch.cuda.is_available() else 'cpu').eval()

    def parse_raw(self,text):
        system=('Extract a robot delivery task. Output ONLY JSON with keys color, destination, action. '
                'color must be red/green/blue; destination A/B; action fetch. '
                'If missing, ambiguous, negated, unsupported, output {"error":"unsupported"}. '
                'Examples: 把红色方块放到A区 -> {"color":"red","destination":"A","action":"fetch"}; '
                '送蓝色积木去B区 -> {"color":"blue","destination":"B","action":"fetch"}; '
                '绿色的送往A区 -> {"color":"green","destination":"A","action":"fetch"}.')
        prompt=self.tokenizer.apply_chat_template([{'role':'system','content':system},
                {'role':'user','content':text}],tokenize=False,add_generation_prompt=True)
        inputs=self.tokenizer(prompt,return_tensors='pt').to(self.model.device)
        with self.torch.inference_mode():
            result=self.model.generate(**inputs,max_new_tokens=85,do_sample=False,
                                       temperature=None,top_p=None,top_k=None,
                                       pad_token_id=self.tokenizer.eos_token_id)
        output=self.tokenizer.decode(result[0,inputs.input_ids.shape[1]:],skip_special_tokens=True)
        match=re.search(r'\{[^{}]*\}',output)
        if not match:raise ValueError(f'LLM returned invalid JSON: {output}')
        return validate(json.loads(match.group()))

    def parse(self,text):
        proposal=self.parse_raw(text)
        explicit=parse_rules(text)
        if proposal!=explicit:
            raise ValueError('LLM proposal disagrees with the explicit color/destination constraints')
        return proposal
