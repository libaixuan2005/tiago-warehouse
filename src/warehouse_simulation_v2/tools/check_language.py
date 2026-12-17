"""Local, recorded inference. No controller or simulation is started."""
from pathlib import Path
import json
import sys
import time
from warehouse_simulation_v2 import legacy, language

CASES = [
    ('检查仓库中的所有货架，找到三个纸箱，分别送往A、B、C区','deliver','ABC'),
    ('找到两个纸箱，分别送到A区和B区','deliver','AB'),
    ('请把纸箱送往C区','deliver','C'), ('把一个纸箱送到A区','deliver','A'),
    ('给B区送一箱','deliver','B'), ('把纸箱分别送到C、B、A区','deliver','CBA'),
    ('巡逻整个仓库，发现纸箱就上报','patrol',''),
    ('盘点九个货架','audit',''), ('去有纸箱的货架旁','find',''),
    ('把纸箱分别送到A、B、C区','deliver','ABC'),
    ('不要配送纸箱到B区',None,''), ('把水瓶送到B区',None,''),
    ('把三个纸箱送到A区',None,''), ('把纸箱送到B区或C区',None,''),
    ('请去D区',None,''), ('把箱子送过去',None,'')]


if __name__=='__main__':
    infer=language.engine(Path.home()/'tiago_course_ws/models/qwen2.5-0.5b')
    records=[]
    for text, intent, zones in CASES:
        start=time.monotonic()
        try:
            row=language.parse(text,infer)
            correct=(row['action'],row['zones'])==(intent,zones)
        except ValueError as exc:
            row=dict(instruction=text,error=str(exc))
            correct=intent is None
        row.update(correct=correct,expected=intent,expected_zones=zones,seconds=time.monotonic()-start)
        print(correct,text,row.get('raw',row.get('error')),flush=True)
        records.append(row)
    Path(sys.argv[1]).write_text(json.dumps(records,ensure_ascii=False,indent=2))
