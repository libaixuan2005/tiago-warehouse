import json
from types import SimpleNamespace
from unittest.mock import Mock
import threading

import pytest
from warehouse_planning.routes import Roadmap
from warehouse_simulation_v2 import series, language
from warehouse_simulation_v2.mission import Mission
from warehouse_simulation_v2.online import OrderInbox
from warehouse_simulation_v2.scene import STARTS, build
from warehouse_map import WarehouseMap


@pytest.mark.parametrize('text', ['不要送一箱到A区','把水瓶送到A区','把纸箱送到D区','把三个纸箱送到A区',
                                 '送纸箱到A区或B区','搬三号架的纸箱到C区','去一号货架',''])
def test_validation_before_model(text):
    infer = Mock()
    with pytest.raises(ValueError):
        language.parse(text, infer)
    infer.assert_not_called()


def test_verify_model():
    text = '先检查货架，找到两个箱子，送往B、A区'
    with pytest.raises(ValueError):
        language.parse(text,lambda query:'{"action":"deliver","zones":"AB"}')
    result = language.parse(text,lambda query:'{"action":"deliver","zones":"BA"}')
    assert result['zones']=='BA'
    assert language.validate('清点整个仓库')['action']=='audit'
    assert language.validate('去有纸箱的货架旁')['action']=='find'


def test_home_is_not_a_loading_dock(tmp_path):
    build(tmp_path/'home',42)
    world=WarehouseMap(tmp_path/'home/layout')
    roadmap=Roadmap(world.planner)
    for r,start in STARTS.items():
        path=roadmap.route(world.goals['shelf1'],start,docking=False)
        assert path[-1]==start[:2]
        assert all(roadmap.clear(a,b) for a,b in zip(path,path[1:]))


class TestFleetStub:
    __test__=False
    offer_orders=Mission.offer_orders
    unavailable=Mission.unavailable

    def __init__(self,count=3):
        self.robots=['r1','r2','r3'][:count]
        self.zones=['A','B','C']
        self.inventory={s:dict(state='available') for s in 'xyz'}
        self.traffic=SimpleNamespace(condition=threading.Condition(),
                                     poses={r:((1.,0.),0.) for r in self.robots})
        self.world=SimpleNamespace(goals={s:[4.,5.] for s in 'xyzABC'})
        self.charge=[]
        self.record=lambda phase,**data:self.charge.append((phase,data))
        self.update_stock=lambda shelf,**data:self.inventory[shelf].update(data)
        self.lock=threading.RLock()
        self.offer_changed=threading.Event()
        self.offer={}
        self.declined=None
        self.offer_seconds=0.
        self.width=0
        self.sources=[]
        self.inbox=None
        self.withdraw=''
        self.now=lambda:1.

    def costs(self):
        return {(a,b):1 for a in self.robots+list('xyz') for b in 'xyzABC'}


def execute(fleet,r,order):
    s,z=order
    assert fleet.inventory[s]['state']=='reserved'
    fleet.update_stock(s,state='empty')
    return dict(phase='DELIVERED',order=order,receipt={'station':z})


def test_one_robot_three_orders(monkeypatch):
    monkeypatch.setattr(series,'execute',execute)
    fleet=TestFleetStub(1)
    fleet.sources=list('zyx')
    rows={}
    series.run_series(fleet,rows)
    assert [row['order'] for row in rows.values()]==[('z','A'),('y','B'),('x','C')]
    assert [row['wave'] for row in rows.values()]==[1,2,3]


def test_decline_full_batch_no_loss(monkeypatch):
    monkeypatch.setattr(series,'execute',execute)
    fleet=TestFleetStub()
    fleet.withdraw='r2'
    fleet.sources=list('xyz')
    rows={}
    series.run_series(fleet,rows)
    assert rows['order-2']['order']==('y','B')
    assert len(rows)==3 and all(x['robot']!='r2' for x in rows.values())
    assert any(phase=='HANDOFF' for phase,_ in fleet.charge)
    fleet.unavailable(SimpleNamespace(data='r1'))
    assert fleet.charge[-1][0]=='WITHDRAW_REJECTED'


def test_online_reuse(monkeypatch):
    fleet=TestFleetStub(1)
    fleet.inbox=OrderInbox(fleet)
    fleet.zones=['A']
    fleet.width=1
    def submit(f,r,order):
        req=SimpleNamespace(data=json.dumps({'id':'second','zone':'A'}))
        f.inbox.receive(req)
        return execute(f,r,order)
    monkeypatch.setattr(series,'execute',submit)
    out=Mock()
    monkeypatch.setattr(series,'outbound',out)
    rows={}
    series.run_series(fleet,rows)
    assert list(rows)==['order-1','second']
    out.assert_called_once_with(fleet,'A',rows['order-1'])
    assert not fleet.inbox.open


def test_failed_delivery_never_leaves():
    with pytest.raises(RuntimeError):
        series.outbound(None,'A',dict(phase='FAILED'))
